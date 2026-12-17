#include "SLU.h"
#include "ProtocolConstants.h" // [DW]

soslab::SLU::SLU()
{
	std::cout << "SLU created." << std::endl;

	frameData_.rows = 260;
	frameData_.cols = 1200;
	frameData_.echoNum = 1;
	frameData_.frameNum = 0;
	frameData_.lidarId = 0;

	frameData_.ambient.resize(frameData_.cols * frameData_.rows);
	frameData_.intensity = std::vector<std::vector<uint32_t>>(frameData_.echoNum, std::vector<uint32_t>(frameData_.rows * frameData_.cols, 0));
	frameData_.depth = std::vector<std::vector<uint32_t>>(frameData_.echoNum, std::vector<uint32_t>(frameData_.rows * frameData_.cols, 0));
	frameData_.points = std::vector<std::vector<Points>>(frameData_.echoNum, std::vector<Points>(frameData_.rows * frameData_.cols, Points()));
	
	frameData_.timestamp.resize(frameData_.cols);

	angleReconstruction();
}

// [DW] SL-U capabilities for the DriveWorks plugin.
soslab::SensorSpec soslab::SLU::spec() const
{
	SensorSpec s;
	s.rows = soslab::protocol::slu::kRows;
	s.cols = soslab::protocol::slu::kCols;
	s.maxEcho = 1;
	s.maxPacketBytes = soslab::protocol::slu::kStreamPacketBytes;
	s.defaultFps = soslab::protocol::slu::kFps;
	s.intensityScale = soslab::protocol::slu::kIntensityScale;
	return s;
}

soslab::SLU::~SLU()
{
	std::cout << "SLU deleted." << std::endl;
}

bool soslab::SLU::supports(Feature f) const
{
	switch (f)
	{
	case Feature::StreamEnable:
	case Feature::AngleTableEnable:
		return true;
	default:
		std::cerr << "Selected feature is not supported in SLU.\n";
		return false;
	}
}

bool soslab::SLU::buildCommand(const Request& req, soslab::MessageBase& msg, std::vector<std::vector<uint8_t>>& totalProtocol)
{
	switch (req.feature)
	{
	case Feature::StreamEnable:		totalProtocol = createBooleanMessage("command", msg); break;
	case Feature::AngleTableEnable: totalProtocol = createAngleTableReadMessage("command", "json_read_angle"); break;
	default:						std::cerr << "Wrong feature to build SLU command.\n"; return false;

	}

	return !totalProtocol.empty();
}

bool soslab::SLU::parseCommand(const Request& req, const std::vector<uint8_t>& pkt, soslab::MessageBase& out, bool& isFinish)
{
	bool retval = false;

	switch (req.feature)
	{
	case Feature::StreamEnable:		retval = validateJsonAck(pkt, out); break;
	case Feature::AngleTableEnable: retval = parseAngleResponse(pkt, isFinish); break;
	default:				std::cerr << "Wrong feature to build SLU command.\n"; return false;
	}

	return retval;
}

soslab::packetStatus soslab::SLU::classifyPacket(const std::vector<uint8_t>& pkt) const
{
	if (pkt.size() < sizeof(header::headerSLU)) return packetStatus::INVALID;

	header::headerSLU h{};
	std::memcpy(&h, pkt.data(), sizeof(header::headerSLU));

	if (memcmp(h.header, "SUUSR", 5) != 0)	return packetStatus::UNKNOWN;
	return packetStatus::STREAM;
}


std::vector<std::vector<uint8_t>> soslab::SLU::createBooleanMessage(std::string key, const soslab::MessageBase& dtn)
{
	std::vector<std::vector<uint8_t>> totalCmd;
	std::vector<uint8_t> cmd;
	soslab::Message::GeneralMessage<bool> boolMsg = static_cast<const soslab::Message::GeneralMessage<bool>&>(dtn);

	json_t payload;
	std::string subKey = (boolMsg.data) ? "run" : "stop";

	if (boolMsg.data)
	{
		payload[key] = json_t::object();
		payload[key][subKey] = 0;
	}
	else
	{
		payload[key] = subKey;
	}

	std::string jsonStr = payload.dump();

	cmd.assign(jsonStr.begin(), jsonStr.end());
	totalCmd.push_back(cmd);
	return totalCmd;
}

bool soslab::SLU::validateJsonAck(const std::vector<uint8_t>& ack, soslab::MessageBase& out)
{
	bool retval = false;
	if (json_t::accept(ack.begin(), ack.end()))
	{
		json_t ackJson;
		ackJson = json_t::parse(ack.begin(), ack.end());
		if (ackJson.contains("json_ack"))
		{
			retval = true;
			return ackJson["json_ack"].get<bool>();
		}
	}

	return retval;
}

bool soslab::SLU::parseStreamData(const std::vector<uint8_t>& packetData)
{
	header::headerSLU headerInfo;
	memcpy(&headerInfo, packetData.data(), sizeof(header::headerSLU));

	if (memcmp(headerInfo.header, "SUUSR", 5) != 0) return false;
	return buildStreamData(packetData);
}

bool soslab::SLU::buildStreamData(const std::vector<uint8_t>& packetData)
{
	if (packetData.size() < sizeof(header::headerSLU))
	{
		return false;
	}

	header::headerSLU headerInfo;
	memcpy(&headerInfo, packetData.data(), sizeof(header::headerSLU));
	const size_t expectedPacketSize = sizeof(header::headerSLU) + headerInfo.payloadSize;
	if (packetData.size() < expectedPacketSize)
	{
		return false;
	}

	int offset = sizeof(header::headerSLU);

	if (headerInfo.fragmentIdx == 0)
	{
		frameData_.frameNum = headerInfo.frameCount;
		frameData_.timestamp[0] = headerInfo.timestamp;
	}


	while (offset + static_cast<int>(sizeof(header::headerSLUSlot)) <= static_cast<int>(packetData.size()))
	{
		header::headerSLUSlot slotInfo;
		memcpy(&slotInfo, packetData.data() + offset, sizeof(header::headerSLUSlot));
		offset += sizeof(header::headerSLUSlot);

		if (offset + slotInfo.dataLength > static_cast<int>(packetData.size()))
		{
			break;
		}

		const uint8_t* payload = packetData.data() + offset;
		offset += slotInfo.dataLength;

		int payloadOffset = 0;
		for (int r = 0; r < slotInfo.pixelNum; r++)
		{
			for (int e = 0; e < slotInfo.echoNum; e++)
			{
				uint8_t ambient = 0;
				uint8_t intensity = 0;
				uint32_t depth = 0;

				memcpy(&ambient, payload + payloadOffset, sizeof(uint8_t));
				payloadOffset += sizeof(uint8_t);
				memcpy(&intensity, payload + payloadOffset, sizeof(uint8_t));
				payloadOffset += sizeof(uint8_t);
				memcpy(&depth, payload + payloadOffset, sizeof(uint16_t));
				depth = depth * slotInfo.distUnit;
				payloadOffset += sizeof(uint16_t);

				int padding = 0;
				if ((r / 20) % 2 == 1)
				{
					padding = -13;	// temporary value
				}

				const int idx = r * slotInfo.totalIdx + slotInfo.idx + padding;
				if (slotInfo.idx + padding < 0) continue;	// shifted slot 0~13: do not wrap into previous row

				if (idx < 0 || idx >= static_cast<int>(frameData_.cols * frameData_.rows) || 
					slotInfo.idx >= frameData_.cols)
				{
					continue;
				}

				if (e == 0)
				{
					frameData_.ambient[idx] = static_cast<uint32_t>(ambient);
				}
				frameData_.intensity[e][idx] = static_cast<uint32_t>(intensity);
				frameData_.depth[e][idx] = static_cast<uint32_t>(depth);

				// angleReconstruction
				const uint8_t mirrorIdx = slotInfo.mirrorIdx;
				if (mirrorIdx >= 4)
				{
					continue;
				}
				
				const float slotAzimuth = slotInfo.azimuth;
				
				const int angleIdx = (static_cast<int>(mirrorIdx) * frameData_.rows + r) * frameData_.cols + slotInfo.idx;

				if (angleIdx < 0 || angleIdx >= static_cast<int>(thetaOffset_.size()))
				{
					continue;
				}

				const float d2r = 3.14159265358979323846f / 180.0f;
				const float theta = slotAzimuth * d2r + thetaOffset_[angleIdx];
				const float phi = phi_[angleIdx];

				frameData_.points[e][idx].x = depth * cos(phi) * cos(theta);
				frameData_.points[e][idx].y = depth * cos(phi) * sin(theta);
				frameData_.points[e][idx].z = depth * sin(phi);
			}
		}

		if ((headerInfo.fragmentIdx == headerInfo.fragmentTotalIdx - 1) && (slotInfo.idx == slotInfo.totalIdx- 1))
		{
			if (frameBuffer != nullptr)
			{
				frameBuffer->push(std::make_shared<FrameData>(frameData_));
			}
		}
	}

	return true;
}

void soslab::SLU::angleReconstruction()
{
	// angle reconstruction
	const int rows = frameData_.rows;
	const int cols = frameData_.cols;
	const int mirrorNum = 4;
	const int rawRowStep = 2;
	const int rawColStep = 2;
	const float d2r = 3.14159265358979323846f / 180.0f;

	thetaOffset_.assign(mirrorNum * rows * cols, 0.0f);
	phi_.assign(mirrorNum * rows * cols, 0.0f);

	const std::vector<double>* azOffset[4] = {
		&m0_azimuth_offset_param,
		&m1_azimuth_offset_param,
		&m2_azimuth_offset_param,
		&m3_azimuth_offset_param
	};

	const std::vector<double>* elCalib[4] = {
		&m0_elevate_cal_param,
		&m1_elevate_cal_param,
		&m2_elevate_cal_param,
		&m3_elevate_cal_param
	};

	const std::vector<double>* elSlotIdx[4] = {
		&m0_elevate_slot_index_param,
		&m1_elevate_slot_index_param,
		&m2_elevate_slot_index_param,
		&m3_elevate_slot_index_param
	};

	const std::vector<double>* elSlotOffset[4] = {
		&m0_elevate_slot_offset_param,
		&m1_elevate_slot_offset_param,
		&m2_elevate_slot_offset_param,
		&m3_elevate_slot_offset_param
	};

	for (int m = 0; m < mirrorNum; ++m)
	{
		const auto& azOff = *azOffset[m];
		const auto& elCal = *elCalib[m];
		const auto& elIdx = *elSlotIdx[m];
		const auto& elOff = *elSlotOffset[m];
		
		if (azOff.empty() || elCal.empty() || elIdx.size() < 2 || elOff.size() < 2)
		{
			continue;
		}

		for (int r = 0; r < rows; ++r)
		{
			const int rawRow = r * rawRowStep;
			if (rawRow >= static_cast<int>(azOff.size()) || rawRow >= static_cast<int>(elCal.size()))
			{
				continue;
			}

			for (int c = 0; c < cols; ++c)
			{
				const int rawCol = c * rawColStep;

				int left = 0;
				int right = 1;

				if (rawCol <= elIdx.front())
				{
					left = 0;
					right = 1;
				}
				else if (rawCol >= elIdx.back())
				{
					left = static_cast<int>(elIdx.size()) - 2;
					right = static_cast<int>(elIdx.size()) - 1;
				}
				else
				{
					for (int i = 0; i < static_cast<int>(elIdx.size()) - 1; ++i)
					{
						if (rawCol >= elIdx[i] && rawCol <= elIdx[i + 1])
						{
							left = i;
							right = i + 1;
							break;
						}
					}
				}

				const double x0 = elIdx[left];
				const double x1 = elIdx[right];
				const double y0 = elOff[left];
				const double y1 = elOff[right];
				const double t = (static_cast<double>(rawCol) - x0) / (x1 - x0);
				const double interpolatedElOff = y0 + t * (y1 - y0);

				const double thetaOffsetDeg = azOff[rawRow];
				const double phiDeg = elCal[rawRow] + interpolatedElOff;

				const int outIdx = (m * rows + r) * cols + c;
				thetaOffset_[outIdx] = static_cast<float>(thetaOffsetDeg * d2r);
				phi_[outIdx] = static_cast<float>(phiDeg * d2r);
			}
		}
	}
}

std::vector<std::vector<uint8_t>> soslab::SLU::createAngleTableReadMessage(std::string key, const std::string& msg)
{
	angleRxDepth_ = 0;
	angleRx_.clear();

	std::vector<std::vector<uint8_t>> totalCmd;
	std::vector<uint8_t> cmd;

	json_t payload;
	payload[key] = msg;

	std::string jsonStr = payload.dump();

	cmd.assign(jsonStr.begin(), jsonStr.end());
	totalCmd.push_back(cmd);
	return totalCmd;
}

bool soslab::SLU::parseAngleResponse(const std::vector<uint8_t>& pkt, bool& isFinish)
{
	const size_t kAngleRxMax = 64 * 1024;
	const bool isJsonChunk = !angleRx_.empty() || (!pkt.empty() && pkt.front() == '{');

	if (isJsonChunk)
	{
		for (const uint8_t c : pkt)
		{
			if (c == '{')
			{
				angleRxDepth_++;
			}
			else if (c == '}')
			{
				angleRxDepth_--;
			}
		}

		angleRx_.insert(angleRx_.end(), pkt.begin(), pkt.end()); // Accumulation : Angle packet
	}

	// End Decision : top middle brace -> close
	isFinish = !isJsonChunk || angleRxDepth_ <= 0 || angleRx_.size() > kAngleRxMax;

	if (!isFinish)
	{
		return true;
	}

	const bool applied = applyAngleTable(angleRx_);

	if (!applied)
	{
		std::cerr << "SLU: Failed to read angle table from sensor. Current angle table is kept.\n";
	}

	// For another connection
	angleRx_.clear();
	return applied;
}

// Valid decision -> Apply
bool soslab::SLU::applyAngleTable(const std::vector<uint8_t>& response)
{
	const size_t kMirrorNum = 4;
	const size_t kRowParamSize = 520;
	const size_t kSlotParamSize = 6;

	const char* const kParamNames[4] = { "azim_ofst", "elev", "elev_slot_idx", "elev_slot_ofst" };
	const char* const kLegacyParamNames[4] = { "azimuth_offset_param", "elevate_cal_param", "elevate_slot_index_param", "elevate_slot_offset_param" };

	const size_t kParamSizes[4] = { kRowParamSize, kRowParamSize, kSlotParamSize, kSlotParamSize };

	std::vector<double>* const tables[4][4] = {
		{ &m0_azimuth_offset_param, &m0_elevate_cal_param, &m0_elevate_slot_index_param, &m0_elevate_slot_offset_param },
		{ &m1_azimuth_offset_param, &m1_elevate_cal_param, &m1_elevate_slot_index_param, &m1_elevate_slot_offset_param },
		{ &m2_azimuth_offset_param, &m2_elevate_cal_param, &m2_elevate_slot_index_param, &m2_elevate_slot_offset_param },
		{ &m3_azimuth_offset_param, &m3_elevate_cal_param, &m3_elevate_slot_index_param, &m3_elevate_slot_offset_param }
	};

	// response == angleRx_. -> [json_t]root
	const json_t root = json_t::parse(response.begin(), response.end(), nullptr, false);

	if (root.is_discarded() || !root.is_object())
	{
		return false;
	}

	const bool isLegacy = root.contains("ANGLE_CAL");

	std::vector<double> parsed[4][4];
	for (size_t m = 0; m < kMirrorNum; ++m)
	{
		for (size_t k = 0; k < 4; ++k)
		{
			const json_t* values = nullptr;
			if (isLegacy)
			{
				const json_t& cal = root["ANGLE_CAL"];
				const std::string key = "m" + std::to_string(m) + "_" + kLegacyParamNames[k];

				if (!cal.contains(key))
				{
					return false;
				}

				values = &cal[key];
			}
			else
			{
				if (!root.contains(kParamNames[k]))
				{
					return false;
				}

				const json_t& mirrors = root[kParamNames[k]];

				if (!mirrors.is_array() || mirrors.size() != kMirrorNum)
				{
					return false;
				}
				values = &mirrors[m];
			}

			if (!values->is_array() || values->size() != kParamSizes[k])
			{
				return false;
			}

			for (const json_t& v : *values)
			{
				if (!v.is_number())
				{
					return false;
				}
			}

			parsed[m][k] = values->get<std::vector<double>>();
		}

		const std::vector<double>& slotIndex = parsed[m][2];
		for (size_t i = 1; i < slotIndex.size(); ++i)
		{
			if (slotIndex[i] <= slotIndex[i - 1])
			{
				return false;
			}
		}
	}

	for (size_t m = 0; m < kMirrorNum; ++m)
	{
		for (size_t k = 0; k < 4; ++k)
		{
			tables[m][k]->swap(parsed[m][k]);
		}
	}

	angleReconstruction();
	return true;
}