#pragma once

#include "episode_driver/episode_transport.hpp"

namespace episode {
// 状态读取专用客户端：共用 TCP 传输，但本类没有运动、夹爪、急停入口。
class EpisodeStateClient {
public:
    EpisodeStateClient(const std::string& ip = "127.0.0.1", int port = 12345,
                       int timeout_ms = 3000) : transport_(ip, port, timeout_ms) {}

    //厂家资料 5.4.9：返回六个角度（度），CAN 读取失败可返回 null；本类不转换单位。
    json get_motor_angles() {
        json command;
        command["action"] = "get_motor_angles";
        return send_command(command);
    }

    //厂家 5.4.10：返回原始 4x4 矩阵，单位由调用者明确配置。
    json get_T() { return send_command({{"action", "get_T"}}); }

    json get_pose(const std::string& rotation_order = "xyz") {
        if (rotation_order != "xyz" && rotation_order != "zyx")
            throw std::invalid_argument("rotation order must be xyz or zyx");
        json command;
        command["action"] = "get_pose";
        command["params"] = rotation_order;
        return send_command(command);
    }

    // Python None 在标准 JSON 中是 null；不能把缺失值当成 0。
    static std::vector<double> six_numbers(const json& result) {
        if (result.is_null()) throw std::runtime_error("invalid state: null (Python None)");
        if (!result.is_array() || result.size() != 6)
            throw std::runtime_error("invalid state: expected an array of 6 numbers");
        std::vector<double> values;
        for (const auto& item : result) {
            if (!item.is_number())
                throw std::runtime_error("invalid state: null or non-numeric element");
            const double value = item.get<double>();
            if (!std::isfinite(value)) throw std::runtime_error("invalid state: non-finite number");
            values.push_back(value);
        }
        return values;
    }

private:
    json send_command(const json& command) { return transport_.send_command(command); }
    EpisodeTransport transport_;
};
} // namespace episode
