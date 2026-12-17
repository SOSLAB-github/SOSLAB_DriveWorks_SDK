/************************************************************************************************
Copyright (C) 2025 SOSLAB Co., Ltd.
All rights reserved.

TODO: LINSENSE INFORMATION
************************************************************************************************/

#ifndef SOSLAB_SENSOR_H
#define SOSLAB_SENSOR_H


#include "soslabTypedef.h"
#include "LidarFeature.h"
#include "GeneralMessage.h"
#include "ringBuffer.h"
#include "json.hpp"
#include "ProtocolHeader.h"
#include "Endian.h"
#include <vector>
#include <functional>

namespace soslab
{
	enum class packetStatus
	{
		STREAM,
		RESPONSE,
		INVALID,
		STATUS,
		ALARM,
		UNKNOWN
	};

	class LidarRuntime;

	// [DW] Fixed sensor capabilities, known before any packet arrives.
	// Used by hosts that must size buffers up front (e.g. the DriveWorks plugin).
	// All zero means "not provided for this sensor".
	struct SensorSpec
	{
		uint16_t rows = 0;            // rows per frame
		uint16_t cols = 0;            // points per row
		uint8_t  maxEcho = 0;         // maximum number of echoes (multi-echo)
		size_t   maxPacketBytes = 0;  // largest stream (UDP) packet payload
		uint16_t defaultFps = 0;      // nominal frame rate
		float    intensityScale = 0.0f; // [DW] raw intensity -> [0, 1] (display only)
	};

	class Sensor
	{
	public:
		typedef nlohmann::json json_t;

		Sensor() = default;
		virtual ~Sensor() = default;

		virtual lidarType type() const = 0;
		virtual bool supports(Feature f) const = 0;

		static std::shared_ptr<Sensor> createInstance(lidarType lidarTypeValue);

		// [DW] Default: not provided. Sensors that are used by the DriveWorks plugin override this.
		virtual SensorSpec spec() const { return SensorSpec(); }

		packetStatus isValidPacket(const std::vector<uint8_t>& pkt) const;

		void consumePacket(const std::vector<uint8_t>& pkt);

		virtual bool buildCommand(const Request& req, soslab::MessageBase& msg, std::vector<std::vector<uint8_t>>& totalProtocol) = 0;
		virtual bool parseCommand(const Request& req, const std::vector<uint8_t>& pkt, soslab::MessageBase& out, bool& isFinish) = 0;

		// [DW] Moved from private to public so a host other than LidarRuntime can receive parsed frames.
		void registerFrameBuffer(std::shared_ptr<soslab::RingBuffer<std::shared_ptr<soslab::FrameData>>> buffer);
		void removeFrameBuffer();

	protected:
		virtual bool parseStreamData(const std::vector<uint8_t>& rawData) = 0;
		virtual packetStatus classifyPacket(const std::vector<uint8_t>& pkt) const = 0;

		std::shared_ptr<soslab::RingBuffer<std::vector<uint8_t>>> rawBuffer;
		std::shared_ptr<soslab::RingBuffer<std::shared_ptr<soslab::FrameData>>> frameBuffer;
		std::shared_ptr<soslab::RingBuffer<std::vector<uint8_t>>> commandRxBuffer;

	private:
		friend class soslab::LidarRuntime;

		void registerRawBuffer(std::shared_ptr<soslab::RingBuffer<std::vector<uint8_t>>> buffer);
		void removeRawBuffer();
		void registerCommandBuffer(std::shared_ptr<soslab::RingBuffer<std::vector<uint8_t>>> buffer);
		void removeCommandBuffer();

		virtual void registerGL5StreamStatusBuffer(std::shared_ptr<soslab::RingBuffer<GL5StreamStatus>> /*buffer*/) {}
		virtual void removeGL5StreamStatusBuffer() {}
	};
}

#endif

