
#include "tm1550_parser.h"
#include "../../common/point_type.h"

#include <algorithm>
#include <cmath>

namespace timoo {
namespace driver {

double TM1550DataParser::calDistanceThreshold(double dis, float offset) {
	static const double tan_0_0_5 = 0.00087265;
	return (tan_0_0_5 * dis + offset);
}

int TM1550DataParser::Init(const base::DeviceConfig& config) {
	cfg_ = config;

	if (cfg_.distance_resolution > 0.0f) {
		distance_scale_ = 0.9991f * cfg_.distance_resolution;
	} else {
		distance_scale_ = 0.9991f;
	}

	for (size_t rot_index = 0; rot_index < kRotationMaxUnits1550; ++rot_index) {
		const double rotation = (kRotationResolution1550 * static_cast<double>(rot_index)) * M_PI / 180.0;
		cos_rot_table_[rot_index] = std::cos(rotation);
		sin_rot_table_[rot_index] = std::sin(rotation);
	}

	for (auto& line_buffer : pre_points_) {
		line_buffer.clear();
	}

	line_state_last_ = 0;
	line_state_flag_ = false;
	return 0;
}

void TM1550DataParser::setFrameStartInfo(const double& timestamp) {
	pkt_data_ = std::make_shared<base::TimooPacketData>();
	pkt_data_->points.reserve(512);
	pkt_data_->is_last_packet = false;
	pkt_data_->timestamp = timestamp;
}

void TM1550DataParser::setFrameEndInfo(const double& timestamp, int cut_index) {
	pkt_data_->is_last_packet = true;
	pkt_data_->cut_point_index = cut_index;
	pkt_data_->cut_point_time = timestamp;
}

int TM1550DataParser::packetDataParse(const RawDataPtr raw_data) {
	if (raw_data == nullptr || raw_data->d.size() < kPacketMinSize) {
		return -1;
	}

	setFrameStartInfo(raw_data->time.toSec());

	const auto& data = raw_data->d;
	if (!(data[0] == 0x4d && data[1] == 0x53 && data[2] == 0x4f && data[3] == 0x50)) {
		return -1;
	}

	const uint8_t line_id = static_cast<uint8_t>(data[24]);
	bool boundary_at_packet_start = false;
	if (line_id == line_state_last_) {
		if (line_state_last_ == 0) {
			line_state_last_ = 1;
			line_state_flag_ = true;
		} else if (line_state_last_ == 1) {
			line_state_last_ = 0;
		}

		if (line_state_flag_) {
			boundary_at_packet_start = true;
			line_state_flag_ = false;
		}
	}

	if (boundary_at_packet_start) {
		setFrameEndInfo(raw_data->time.toSec(), 0);
	}

	int16_t ver_base = static_cast<int16_t>(static_cast<uint8_t>(data[60]) +
											(static_cast<uint8_t>(data[61]) << 8));

	for (int i = 0; i < kBlockCount; ++i) {
		int32_t azimuth = (static_cast<uint8_t>(data[69 + i * 18]) << 8) +
						  static_cast<uint8_t>(data[68 + i * 18]);

		azimuth = static_cast<int32_t>(std::floor(azimuth * 0.9216));
		azimuth = azimuth * 2;
		azimuth = azimuth - 38000;

		for (int j = 0; j < kLineCount; ++j) {
			base::TimooPoint point;

			uint32_t distance_raw = static_cast<uint8_t>(data[70 + i * 18 + j * 3]) +
									(static_cast<uint8_t>(data[71 + i * 18 + j * 3]) << 8) +
									(static_cast<uint8_t>(data[72 + i * 18 + j * 3]) << 16);
			distance_raw = static_cast<uint32_t>(distance_raw * distance_scale_);
			distance_raw = distance_raw * 2;

			const float ver2 = ver_base * 0.0001f * 2.0f;
			int32_t ver1 = static_cast<int32_t>(ver2 * 1000.0f);
			if (j == 0) {
				ver1 -= 1800;
			} else if (j == 1) {
				ver1 -= 600;
			} else if (j == 2) {
				ver1 += 600;
			} else {
				ver1 += 1800;
			}
			ver1 = -ver1;

			if ((line_id == 32 || line_id == 33 || line_id == 34) && (ver1 + 2300) > 0) {
				continue;
			}

			if (ver1 == 1903 || ver1 == 1828 || ver1 == -1659 ||
				ver1 == -1584 || ver1 == -1509 || ver1 == 1753) {
				continue;
			}

			static const float correct_theta = 2700.0f;
			int32_t correct_azimuth = azimuth;
			const int32_t horizon_offset = static_cast<int32_t>(
				std::floor((3111 - ver1) / 6200.0 * correct_theta));
			const int32_t vertical_offset = static_cast<int32_t>(
				std::floor(std::abs(correct_azimuth) / 38000.0 * horizon_offset));
			if (correct_azimuth > 0) {
				correct_azimuth += vertical_offset;
			} else {
				correct_azimuth -= vertical_offset;
			}

			if (std::abs(correct_azimuth) > 38000) {
				continue;
			}

			static const double theory_angle = 76.0 * 1000 * 0.5;
			static const double test_angle = 61.0 * 1000 * 0.5;
			static const double angle_map_coeff = test_angle / theory_angle;
			correct_azimuth = static_cast<int32_t>(std::floor(correct_azimuth * angle_map_coeff));

			const int ver_final = (ver1 + static_cast<int>(kRotationMaxUnits1550)) % static_cast<int>(kRotationMaxUnits1550);
			const int azimuth_final = (correct_azimuth + static_cast<int>(kRotationMaxUnits1550)) % static_cast<int>(kRotationMaxUnits1550);

			point.distance = static_cast<float>(distance_raw) / 100.0f;
			const double x = point.distance * cos_rot_table_[azimuth_final];
			const double y = point.distance * sin_rot_table_[azimuth_final];
			const double z = point.distance * sin_rot_table_[ver_final];

			point.x = static_cast<float>(x);
			point.y = static_cast<float>(-y);
			point.z = static_cast<float>(z);
			point.angle = static_cast<float>(ver1) * 0.001f;
			point.azimuth = azimuth_final;
			point.intensity = static_cast<uint8_t>(data[82 + i * 18 + j]);
			point.ring_id = j;
			point.time = raw_data->time.toSec();

			if (point.x == 0.0f || point.y == 0.0f || point.z == 0.0f) {
				continue;
			}

			bool p_val = false;
			if (point.distance > distance_lvbo_) {
				p_val = true;
			}

			pre_points_[j].push_back({p_val, point.distance, point});
			if (pre_points_[j].size() > static_cast<size_t>(point_diff_)) {
				if (pre_points_[j].front().valid) {
					pkt_data_->points.push_back(pre_points_[j].front().p);
				}

				pre_points_[j].pop_front();

				const double threshold = calDistanceThreshold(point.distance, 0.05f);
				const double dis1 = std::fabs(pre_points_[j][1].dis - pre_points_[j][0].dis);
				const double dis2 = std::fabs(pre_points_[j][2].dis - pre_points_[j][1].dis);
				if (dis1 < threshold && dis2 < threshold) {
					pre_points_[j][1].valid = true;
				}
			}
		}
	}

	return 0;
}

int TM1550DataParser::parse(const RawDataPtr raw_data) {
	if (raw_data->type == DataType::STATUS) {
		return 0;
	} else if (raw_data->type == DataType::PACKET) {
		return packetDataParse(raw_data);
	}
	return -1;
}

} // namespace driver
} // namespace timoo


