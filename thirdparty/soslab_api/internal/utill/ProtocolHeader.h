/************************************************************************************************
Copyright (C) 2026 SOSLAB Co., Ltd.
All rights reserved.

************************************************************************************************/

#ifndef SOSLAB_PROTOCOLHEADER_H
#define SOSLAB_PROTOCOLHEADER_H

#include <stdint.h>

namespace soslab
{
	namespace header
	{
#pragma pack(push, 1)
		// GL Lidar Packet
		enum class PayloadSM : uint8_t
		{
			SM_SET = 0,
			SM_GET,
			SM_STREAM,
			SM_ERROR = 255
		};

		enum class PayloadBI : uint8_t
		{
			PC2DEV = 0x23,
			DEV2PC = 0x32
		};

		struct headerGL5
		{
			uint8_t ps0 = 0xC3;
			uint8_t ps1 = 0x51;
			uint8_t ps2 = 0xA1;
			uint8_t ps3 = 0xF8;
			uint16_t total_length = 0x000F;
			uint8_t pageIdx;
			uint8_t pageLength;
			PayloadSM sm;
			PayloadBI bi;
			uint16_t cat = 0x020A;
		};

		// ML Lidar Packet Header
		struct headerMLX
		{
			char header[8];
			uint64_t timestamp;
			uint64_t status;
			union
			{
				struct
				{
					uint8_t multi_echo : 1;
					uint8_t rsvd : 4;
					uint8_t ambient_disable : 1;
					uint8_t depth_disable : 1;
					uint8_t intensity_disable : 1;
				}type;
				uint8_t packet_type;
			};
			uint8_t frame_id;
			uint8_t row_number;
			uint8_t rsvd[5];
		};

		//MLU Lidar Packet Header
		struct headerMLUv10
		{
			char header[8];
			uint16_t frame_id;
			uint64_t timestamp;
			uint8_t type;
			uint8_t hroll_vroll;
		};

		//MLU Lidar Packet Header
		struct headerMLUv20
		{
			char header[8];
			uint16_t frame_id;
			uint64_t timestamp;
			uint64_t status;
			uint8_t type;
			uint8_t hroll;
			uint8_t vroll;
		};

		// SL Lidar Packet Header
		struct headerSLU
		{
			char header[8];
			uint16_t payloadSize;
			uint8_t  frameCount;
			uint8_t  rsv0;
			uint16_t rsv1;
			uint16_t rsv2;
			uint16_t fragmentIdx;
			uint16_t fragmentTotalIdx;
			uint64_t timestamp;
		};
		struct headerSLUSlot
		{
			uint16_t dataLength;
			uint16_t pixelNum;
			uint8_t echoNum : 4;
			uint8_t mirrorIdx : 4;
			uint16_t rsv0;
			uint8_t distUnit;
			float azimuth; // degree
			uint16_t totalIdx;
			uint16_t idx;
			uint64_t timestamp;
			uint64_t rsv1;
		};
#pragma pack(pop)
	}
}
#endif