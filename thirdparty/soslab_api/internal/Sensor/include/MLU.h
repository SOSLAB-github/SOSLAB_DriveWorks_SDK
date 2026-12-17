#ifndef SOSLAB_MLU_H
#define SOSLAB_MLU_H

#include "Sensor.h"

namespace soslab
{
	class MLU : public Sensor
	{
	public:
		MLU();
		~MLU();

		virtual lidarType type() const override { return lidarType::MLU; }
		virtual bool supports(Feature f) const override;
		virtual SensorSpec spec() const override; // [DW]

		virtual bool buildCommand(const Request& req, soslab::MessageBase& msg, std::vector<std::vector<uint8_t>>& totalProtocol) override;
		virtual bool parseCommand(const Request& req, const std::vector<uint8_t>& pkt, soslab::MessageBase& out, bool& isFinish) override;

	protected:
		virtual packetStatus classifyPacket(const std::vector<uint8_t>& pkt) const override;
		virtual bool parseStreamData(const std::vector<uint8_t>& packetData) override;

		//Create Protocol
		std::vector<std::vector<uint8_t>> createBooleanMessage(std::string key, const soslab::MessageBase& dtn);
		std::vector<std::vector<uint8_t>> createRequestMessage(std::string key, const Request& req);
		std::vector<std::vector<uint8_t>> createJsonMessage(std::string key, const soslab::MessageBase& dtn);
		std::vector<std::vector<uint8_t>> createNetworkSettingMessage(const soslab::MessageBase& dtn);

		//Parser Protocol
		bool validateJsonAck(const std::vector<uint8_t>& ack, soslab::MessageBase& out);
		bool validatePTPStatusMessageAck(const std::vector<uint8_t>& ack, soslab::MessageBase& out);
		bool validateEthernetInfoJson(const std::vector<uint8_t>& ack, soslab::MessageBase& out);

	private:
		std::vector<FrameData> frameDataVec;

		bool buildStreamData(const std::vector<uint8_t>& packetData);

		//MLU Parameter
		int numCol = 256;
		int numRow = 192;
		int numTotalSize = numCol * numRow;

		int numSegmentCol = 256;
		int numSegmentRow = 6;

		// [DW] Per head (frameDataVec index): next expected vroll and whether
		// the current frame has received every segment from 0 in order
		static constexpr int kMaxHeads = 4;
		int nextVroll[kMaxHeads] = {0, 0, 0, 0};
		bool inOrder[kMaxHeads] = {false, false, false, false};
	};

}

#endif

