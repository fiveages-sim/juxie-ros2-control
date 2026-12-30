#include "juxie_ros2_control/jx_hardware.h"
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <sstream>
#include <thread>
#include <chrono>
#include <cstring>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

namespace juxie_ros2_control {

int16_t JxHardware::angleToInt16(double angle) {
    // 将输入角度限制在[-180, 180]度范围内
    double clamped_angle = std::clamp(angle, ANGLE_MIN, ANGLE_MAX);    
    // 计算角度在范围内的比例（0~1）
    double ratio = (clamped_angle - ANGLE_MIN) / (ANGLE_MAX - ANGLE_MIN);
    
    // === 新协议适配 START: CSP位置范围[-32668, 32668]对应[-180°, 180°] ===
    int32_t raw_value = RAW_MIN + ratio * (RAW_MAX - RAW_MIN);
    int32_t clamped_raw = std::clamp(raw_value, (int32_t)RAW_MIN, (int32_t)RAW_MAX);
    // === 新协议适配 END ===
    return static_cast<int16_t>(clamped_raw);
}

double JxHardware::int16ToAngle(int16_t int_val) {
    // 计算计数在协议范围内的比例（0~1）
    double ratio = (int_val - RAW_MIN) / static_cast<double>(RAW_MAX - RAW_MIN);
    
    // 将比例映射到角度范围[-180, 180]度
    double angle = ANGLE_MIN + ratio * (ANGLE_MAX - ANGLE_MIN);
    
    return std::round(angle * 1000) / 1000;
}

// === ROS2 Control 初始化接口 ===
hardware_interface::CallbackReturn JxHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
    if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto get_param = [&](const std::string& name, const std::string& default_val) {
        auto it = info_.hardware_parameters.find(name);
        return it != info_.hardware_parameters.end() ? it->second : default_val;
    };
    error_pub_ = get_node()->create_publisher<std_msgs::msg::Int64>("/Base_HardwareError", 10);
    RCLCPP_INFO(get_node()->get_logger(), "Error publisher created on /Base_HardwareError");
    if (!get_node()->has_parameter("firmware_versions")) {
        get_node()->declare_parameter<std::vector<std::string>>(
            "firmware_versions", std::vector<std::string>{});
    }
    param_callback_handle_ = get_node()->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto& parameter : parameters) {
                if (parameter.get_name() == "firmware_versions" &&
                    firmware_param_writer_thread_.load(std::memory_order_acquire) !=
                        std::this_thread::get_id()) {
                    result.successful = false;
                    result.reason = "firmware_versions is read-only";
                    break;
                }
            }
            return result;
        });
    // 解析核心参数
    can_interface_ = get_param("can_interface", "can0");
    control_period_ms_ = std::stof(get_param("control_period_ms", "1")); // 默认1ms=1000Hz

    max_position_step_nct_ = static_cast<int32_t>(
        std::stoi(get_param("max_position_step_nct", "90")));
    if (max_position_step_nct_ <= 0) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Parameter 'max_position_step_nct' must be > 0, got %d",
                     max_position_step_nct_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 加速度限幅：限制相邻两帧 delta 的变化量；0 关闭
    max_position_accel_nct_ = static_cast<int32_t>(
        std::stoi(get_param("max_position_accel_nct", "10")));
    if (max_position_accel_nct_ < 0) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Parameter 'max_position_accel_nct' must be >= 0, got %d",
                     max_position_accel_nct_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 解析电机ID列表
    std::string motor_ids_str = get_param("motor_ids", "");
    if (motor_ids_str.empty()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Parameter 'motor_ids' is required (e.g. '1,2' or '[1,2]')");
        return hardware_interface::CallbackReturn::ERROR;
    }
    motor_ids_str.erase(std::remove(motor_ids_str.begin(), motor_ids_str.end(), '['), motor_ids_str.end());
    motor_ids_str.erase(std::remove(motor_ids_str.begin(), motor_ids_str.end(), ']'), motor_ids_str.end());
    std::istringstream iss_ids(motor_ids_str);
    std::string token;
    motor_ids_.clear();
    while (std::getline(iss_ids, token, ',')) {
        motor_ids_.push_back(static_cast<uint8_t>(std::stoi(token)));
    }
    if (motor_ids_.size() != info_.joints.size()) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Parameter 'motor_ids' count (%zu) does not match joints count (%zu) on %s",
                     motor_ids_.size(), info_.joints.size(), can_interface_.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 初始化数据存储
    size_t motor_count = motor_ids_.size();
    joint_positions_.resize(motor_count, 0.0);
    joint_velocities_.resize(motor_count, 0.0);
    joint_efforts_.resize(motor_count, 0.0);
    joint_position_commands_.resize(motor_count, 0.0);
    raw_position_commands_.resize(motor_count, 0);
    target_raw_position_commands_.resize(motor_count, 0);
    last_sent_raw_commands_.resize(motor_count, 0);
    last_sent_deltas_.resize(motor_count, 0);

    running_ = false;
    is_first_command_ = true;

    // 打印初始化信息
    RCLCPP_INFO(get_node()->get_logger(), "JxHardware initialized:");
    RCLCPP_INFO(get_node()->get_logger(), "  CAN Interface: %s", can_interface_.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "  Control Period: %.2f ms", control_period_ms_);
    RCLCPP_INFO(get_node()->get_logger(), "  Max position step: %d nct/cycle", max_position_step_nct_);
    RCLCPP_INFO(get_node()->get_logger(), "  Max position accel: %d nct/cycle^2%s",
                max_position_accel_nct_,
                max_position_accel_nct_ == 0 ? " (disabled)" : "");
    RCLCPP_INFO(get_node()->get_logger(), "  Motor IDs (count: %zu):", motor_ids_.size());

    for (uint8_t id : motor_ids_) {
        RCLCPP_INFO(get_node()->get_logger(), "    - %d", id);
    }
    
    ///  配置can fd 
    std::string can_config_cmd = 
        "sudo ip link set " + can_interface_ + " down && "  
        "sudo ip link set " + can_interface_ + " up type can "
        "bitrate 1000000 "          // 仲裁段波特率1M
        "dbitrate 5000000 "         // 数据段波特率5M
        "fd on ";                    // 启用FD模式
    
    int config_ret = system(can_config_cmd.c_str());  
    if (config_ret == -1 || WEXITSTATUS(config_ret) != 0) {
        RCLCPP_ERROR(get_node()->get_logger(), " [CAN FD] Failed to configure %s!", can_interface_.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 延时100ms，确保内核完成设备配置

    return hardware_interface::CallbackReturn::SUCCESS;
}

// === 激活硬件（初始化CAN+使能电机+获取初始状态）===
hardware_interface::CallbackReturn JxHardware::on_activate(
    const rclcpp_lifecycle::State & /* previous_state */) {
    RCLCPP_INFO(get_node()->get_logger(), "Activating JxHardware...");
    locked_feedback_len_ = 0;

    // 初始化CAN FD接口（启用1M/5M速率）
    if (!initCanFd()) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN FD initialization failed");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 发送同步帧→获取初始状态（仅初始化时发送一次）
    sendSyncFrame();
    if (!readMotorStates(true)) { 
        RCLCPP_ERROR(get_node()->get_logger(), "Incomplete motor state initialization");
        ::close(can_socket_);
        return hardware_interface::CallbackReturn::ERROR;
    }   

    // 在启动实时控制线程前读取各电机固件版本并更新只读 ROS 参数（总线空闲、无线程竞争）
    readFirmwareVersions();
    publishFirmwareVersionsParameter();
    
    // 初始化命令缓冲区（从当前反馈起步，避免首帧跃迁）
    for (size_t i = 0; i < joint_position_commands_.size(); ++i) {
        joint_position_commands_[i] = joint_positions_[i]; // 弧度
        double angle_deg = joint_positions_[i] * 180.0 / M_PI; // 弧度→角度
        raw_position_commands_[i] = angleToInt16(angle_deg); // 角度→电机计数
        target_raw_position_commands_[i] = raw_position_commands_[i];
        last_sent_raw_commands_[i] = raw_position_commands_[i];
        last_sent_deltas_[i] = 0;
    }

    // 启动控制线程
    running_ = true;
    control_thread_ = std::thread(&JxHardware::controlLoop, this);

    RCLCPP_INFO(get_node()->get_logger(), "JxHardware activated");
    return hardware_interface::CallbackReturn::SUCCESS;
}

// === 停用硬件（停止线程+关闭CAN）===
hardware_interface::CallbackReturn JxHardware::on_deactivate(
    const rclcpp_lifecycle::State & /* previous_state */) {
    RCLCPP_INFO(get_node()->get_logger(), "Deactivating JxHardware...");

    // 停止控制线程
    if (running_) {
        running_ = false;
        if (control_thread_.joinable()) {
            control_thread_.join();
        }
    }

    // 关闭CAN FD接口
    ::close(can_socket_);

    RCLCPP_INFO(get_node()->get_logger(), "JxHardware deactivated");
    return hardware_interface::CallbackReturn::SUCCESS;
}

// === 导出接口 ===
std::vector<hardware_interface::StateInterface::ConstSharedPtr> 
JxHardware::on_export_state_interfaces() {
    std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
        const std::string& joint_name = info_.joints[i].name;
        // 位置状态接口（弧度）
        state_interfaces.push_back(
            std::make_shared<hardware_interface::StateInterface>(
                joint_name, hardware_interface::HW_IF_POSITION, &joint_positions_[i]));
        // 速度状态接口（弧度/秒）
        state_interfaces.push_back(
            std::make_shared<hardware_interface::StateInterface>(
                joint_name, hardware_interface::HW_IF_VELOCITY, &joint_velocities_[i]));
        state_interfaces.push_back(
            std::make_shared<hardware_interface::StateInterface>(
                joint_name, hardware_interface::HW_IF_EFFORT, &joint_efforts_[i]));

    }
    RCLCPP_INFO(get_node()->get_logger(), "Exported %zu state interfaces (position+velocity)", state_interfaces.size());
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr> 
JxHardware::on_export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
        const std::string& joint_name = info_.joints[i].name;
        // 位置命令接口（弧度）
        command_interfaces.push_back(
            std::make_shared<hardware_interface::CommandInterface>(
                joint_name, hardware_interface::HW_IF_POSITION, &joint_position_commands_[i]));
    }
    RCLCPP_INFO(get_node()->get_logger(), "Exported %zu command interfaces (position)", command_interfaces.size());
    return command_interfaces;
}

// === ROS2 Control 读写接口 ===
hardware_interface::return_type JxHardware::read(
    const rclcpp::Time & /* time */, const rclcpp::Duration & /* period */) {
    if (!readMotorStates(false))
    {
        RCLCPP_ERROR(get_node()->get_logger(), "motor error ,return");
        return hardware_interface::return_type::ERROR;
    }
    else
    {
        return hardware_interface::return_type::OK;
    }

}




hardware_interface::return_type JxHardware::write(
    const rclcpp::Time & /* time */, const rclcpp::Duration & /* period */) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // 只更新最新目标；实际下发由控制线程按 max_position_step_nct_ 限速追赶
    for (size_t i = 0; i < joint_position_commands_.size(); ++i) {
        double angle_deg = joint_position_commands_[i] * 180.0 / M_PI;
        target_raw_position_commands_[i] = angleToInt16(angle_deg);
    }

    return hardware_interface::return_type::OK;
}

// === CAN FD初始化（启用FD模式）===
bool JxHardware::initCanFd() {
    can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_socket_ < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN socket create failed: %s", strerror(errno));
        return false;
    }

    strcpy(ifr_.ifr_name, can_interface_.c_str());
    if (ioctl(can_socket_, SIOCGIFINDEX, &ifr_) < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN interface index failed: %s", strerror(errno));
        ::close(can_socket_);
        return false;
    }

    addr_.can_family = AF_CAN;
    addr_.can_ifindex = ifr_.ifr_ifindex;
    if (::bind(can_socket_, (struct sockaddr *)&addr_, sizeof(addr_)) < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN bind failed: %s", strerror(errno));
        ::close(can_socket_);
        return false;
    }

    // 启用CAN FD模式
    int enable_fd = 1;
    if (::setsockopt(can_socket_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN FD enable failed: %s", strerror(errno));
        ::close(can_socket_);
        return false;
    }

    // 将 socket 设为非阻塞，避免 read() 在无数据时阻塞到超时，造成 CM 实时循环 Overrun
    int flags = ::fcntl(can_socket_, F_GETFL, 0);
    if (flags < 0 || ::fcntl(can_socket_, F_SETFL, flags | O_NONBLOCK) < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "CAN set non-blocking failed: %s", strerror(errno));
        ::close(can_socket_);
        return false;
    }

    RCLCPP_INFO(get_node()->get_logger(), "CAN FD initialized: %s (1M/5M, non-blocking)", can_interface_.c_str());
    return true;
}

// === 电机使能 ===
bool JxHardware::enableMotors() {
    uint8_t enable_cmd[] = {0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00};
    for (uint8_t id : motor_ids_) {
        struct canfd_frame frame;
        memset(&frame, 0, sizeof(frame));
        frame.can_id = static_cast<canid_t>(0x600 + id);
        frame.len = 8;
        memcpy(frame.data, enable_cmd, 8);
        if (::write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
            RCLCPP_ERROR(get_node()->get_logger(), "Enable motor %d failed", id);
            ::close(can_socket_);
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
}

// === 发送同步帧 ===
bool JxHardware::sendSyncFrame() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    struct canfd_frame frame;
    memset(&frame, 0, sizeof(frame)); 

    // 同步帧配置
    frame.can_id = static_cast<canid_t>(SYNC_FRAME_ID); 
    frame.len = 1; // 数据长度1字节
    frame.data[0] = 0x00; // 同步帧数据

    // 发送同步帧
    if (::write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Sync frame send failed: %s", strerror(errno));
        return false;
    }

    RCLCPP_INFO(get_node()->get_logger(), "Sync frame sent (ID: 0x%X)", SYNC_FRAME_ID);
    return true;
}

// === 发送 CANopen SDO 请求帧（CAN FD 无 BRS，与驱动其余报文一致）===
bool JxHardware::sendSdoRequest(uint8_t node_id, const uint8_t data[8]) {
    if (can_socket_ < 0 || node_id == 0 || node_id > 127 || data == nullptr) {
        return false;
    }
    struct canfd_frame frame{};
    frame.can_id = static_cast<canid_t>(0x600U + node_id);
    frame.len = 8;
    frame.flags = 0;
    std::memcpy(frame.data, data, 8);
    return ::write(can_socket_, &frame, CANFD_MTU) == static_cast<ssize_t>(CANFD_MTU);
}

// === 读取 CANopen 字符串对象（兼容 Expedited 和 Segmented Upload）===
std::optional<std::string> JxHardware::sdoReadString(
    uint8_t node_id, uint16_t index, uint8_t subindex, int timeout_ms) {
    if (can_socket_ < 0 || node_id == 0 || node_id > 127 || timeout_ms <= 0) {
        return std::nullopt;
    }

    auto trimTrailingNul = [](std::string& s) {
        while (!s.empty() && s.back() == '\0') {
            s.pop_back();
        }
    };

    auto readFrameUntil = [this](struct canfd_frame& out,
                                 std::chrono::steady_clock::time_point deadline) -> bool {
        while (std::chrono::steady_clock::now() < deadline) {
            const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();
            if (remaining_ms <= 0) {
                break;
            }
            struct pollfd pfd{};
            pfd.fd = can_socket_;
            pfd.events = POLLIN;
            const int poll_ms = static_cast<int>(std::min<int64_t>(remaining_ms, 10));
            if (::poll(&pfd, 1, poll_ms) <= 0) {
                continue;
            }
            const ssize_t nbytes = ::read(can_socket_, &out, sizeof(out));
            if (nbytes <= 0) {
                if (nbytes < 0 &&
                    (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                    continue;
                }
                continue;
            }
            const bool is_classic = (nbytes == static_cast<ssize_t>(CAN_MTU)) && (out.len <= 8);
            const bool is_fd = (nbytes == static_cast<ssize_t>(CANFD_MTU)) && (out.len <= 64);
            if ((!is_classic && !is_fd) || (out.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) {
                continue;
            }
            out.can_id &= CAN_EFF_MASK;
            return true;
        }
        return false;
    };

    const uint8_t idx_lo = static_cast<uint8_t>(index & 0xFFU);
    const uint8_t idx_hi = static_cast<uint8_t>((index >> 8) & 0xFFU);
    const uint32_t cob_rsp = 0x580U + node_id;
    const uint8_t init_req[8] = {0x40, idx_lo, idx_hi, subindex, 0, 0, 0, 0};
    if (!sendSdoRequest(node_id, init_req)) {
        return std::nullopt;
    }

    const auto timeout = std::chrono::milliseconds(timeout_ms);
    const auto init_deadline = std::chrono::steady_clock::now() + timeout;

    bool has_size = false;
    uint32_t expected_size = 0;
    bool initiate_received = false;

    while (std::chrono::steady_clock::now() < init_deadline) {
        struct canfd_frame frame{};
        if (!readFrameUntil(frame, init_deadline)) {
            break;
        }
        if (frame.can_id != cob_rsp || frame.len < 8) {
            continue;
        }
        if (frame.data[1] != idx_lo || frame.data[2] != idx_hi || frame.data[3] != subindex) {
            continue;
        }

        const uint8_t cs = frame.data[0];
        if (cs == 0x80) {
            return std::nullopt;
        }
        if ((cs & 0xE2) == 0x42) {
            const size_t count =
                (cs & 0x01) ? (4u - static_cast<size_t>((cs >> 2) & 0x03)) : 4u;
            std::string value(reinterpret_cast<const char*>(frame.data + 4), count);
            trimTrailingNul(value);
            return value;
        }
        if ((cs & 0xE2) == 0x40) {
            has_size = (cs & 0x01) != 0;
            expected_size = static_cast<uint32_t>(frame.data[4]) |
                            (static_cast<uint32_t>(frame.data[5]) << 8) |
                            (static_cast<uint32_t>(frame.data[6]) << 16) |
                            (static_cast<uint32_t>(frame.data[7]) << 24);
            initiate_received = true;
            break;
        }
        return std::nullopt;
    }

    if (!initiate_received) {
        return std::nullopt;
    }

    constexpr int kMaxSdoSegments = 16;
    std::string payload;
    uint8_t toggle = 0;

    for (int segment = 0; segment < kMaxSdoSegments; ++segment) {
        const uint8_t seg_req[8] = {
            static_cast<uint8_t>(toggle ? 0x70 : 0x60), 0, 0, 0, 0, 0, 0, 0};
        if (!sendSdoRequest(node_id, seg_req)) {
            return std::nullopt;
        }

        const auto seg_deadline = std::chrono::steady_clock::now() + timeout;
        bool seg_received = false;

        while (std::chrono::steady_clock::now() < seg_deadline) {
            struct canfd_frame frame{};
            if (!readFrameUntil(frame, seg_deadline)) {
                break;
            }
            if (frame.can_id != cob_rsp || frame.len < 8) {
                continue;
            }

            const uint8_t cs = frame.data[0];
            if (cs == 0x80) {
                return std::nullopt;
            }
            if ((cs & 0xE0) != 0x00 || ((cs >> 4) & 0x01) != toggle) {
                return std::nullopt;
            }

            const bool last = (cs & 0x01) != 0;
            const size_t unused = last ? static_cast<size_t>((cs >> 1) & 0x07) : 0u;
            if (unused > 7u) {
                return std::nullopt;
            }
            const size_t valid = 7u - unused;
            payload.append(reinterpret_cast<const char*>(frame.data + 1), valid);

            if (last) {
                if (has_size && payload.size() > static_cast<size_t>(expected_size)) {
                    payload.resize(static_cast<size_t>(expected_size));
                }
                trimTrailingNul(payload);
                return payload;
            }

            toggle ^= 1;
            seg_received = true;
            break;
        }

        if (!seg_received) {
            return std::nullopt;
        }
    }

    return std::nullopt;
}

void JxHardware::readFirmwareVersions() {
    firmware_versions_.assign(motor_ids_.size(), "unknown");
    std::ostringstream summary;
    for (size_t i = 0; i < motor_ids_.size(); ++i) {
        const uint8_t node = motor_ids_[i];
        const auto version =
            sdoReadString(node, SDO_OBJ_SOFTWARE_VERSION, SDO_SUB_SOFTWARE_VERSION, SDO_TIMEOUT_MS);
        if (version && !version->empty()) {
            firmware_versions_[i] = *version;
        } else {
            RCLCPP_WARN(
                get_node()->get_logger(),
                "Failed to read firmware version (0x100A:00) for joint '%s' (motor_id=%u); using 'unknown'",
                info_.joints[i].name.c_str(), node);
        }
        if (i > 0) {
            summary << ", ";
        }
        summary << info_.joints[i].name << "(id=" << static_cast<unsigned>(node)
                << ")=" << firmware_versions_[i];
    }
    RCLCPP_INFO(
        get_node()->get_logger(), "Juxie firmware versions: interface=%s [%s]",
        can_interface_.c_str(), summary.str().c_str());
}

void JxHardware::publishFirmwareVersionsParameter() {
    struct WriterGuard {
        std::atomic<std::thread::id>& slot;
        explicit WriterGuard(std::atomic<std::thread::id>& target) : slot(target) {
            slot.store(std::this_thread::get_id(), std::memory_order_release);
        }
        ~WriterGuard() { slot.store(std::thread::id{}, std::memory_order_release); }
    } guard(firmware_param_writer_thread_);

    const auto result = get_node()->set_parameter(
        rclcpp::Parameter("firmware_versions", firmware_versions_));
    if (!result.successful) {
        RCLCPP_WARN(
            get_node()->get_logger(),
            "Failed to update ROS parameter 'firmware_versions': %s", result.reason.c_str());
    }
}

// === 发送多控帧（协议0x200，控制多个电机）===
bool JxHardware::sendMultiMotorCommand() {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // 限速 + 限加速追赶最新目标：
    // 1) 速度：每周期 |delta| <= max_position_step_nct_
    // 2) 加速度：|delta - last_delta| <= max_position_accel_nct_（为 0 则跳过）
    // 3) 不越过当前目标（remaining 夹紧），避免指令超调
    for (size_t i = 0; i < motor_ids_.size(); ++i) {
        const int32_t target = target_raw_position_commands_[i];
        const int32_t last = last_sent_raw_commands_[i];
        const int32_t remaining = target - last;

        int32_t desired_delta = remaining;
        if (desired_delta > max_position_step_nct_) {
            desired_delta = max_position_step_nct_;
        } else if (desired_delta < -max_position_step_nct_) {
            desired_delta = -max_position_step_nct_;
        }

        int32_t delta = desired_delta;
        if (max_position_accel_nct_ > 0) {
            const int32_t last_delta = last_sent_deltas_[i];
            const int32_t min_delta = last_delta - max_position_accel_nct_;
            const int32_t max_delta = last_delta + max_position_accel_nct_;
            delta = std::clamp(desired_delta, min_delta, max_delta);
            delta = std::clamp(delta, -max_position_step_nct_, max_position_step_nct_);
        }

        // 本帧不要越过目标；若因此导致 delta 突变，以不超调优先
        if ((remaining >= 0 && delta > remaining) || (remaining <= 0 && delta < remaining)) {
            delta = remaining;
        }

        const int32_t sent = std::clamp(last + delta, static_cast<int32_t>(RAW_MIN),
                                        static_cast<int32_t>(RAW_MAX));
        raw_position_commands_[i] = static_cast<int16_t>(sent);
        last_sent_deltas_[i] = sent - last;
        last_sent_raw_commands_[i] = raw_position_commands_[i];
    }

    uint8_t data[CANFD_MAX_LEN] = {0};
    // 根据锁定的反馈帧长度选择控制字协议：
    // 7字节协议：首帧0xD8，后续0xD0；12字节协议：CSP控制字（首帧带清错位）
    uint8_t control_byte = 0;
    if (locked_feedback_len_ == 7) {
        control_byte = is_first_command_ ? 0xD8 : 0xD0;
    } else {
        control_byte = is_first_command_ ? CTRL_WORD_CSP_CLEAR : CTRL_WORD_CSP;
    }

    // 填充每个电机的控制包（7字节/个，共8个）
    for (size_t i = 0; i < motor_ids_.size(); ++i) {
        int pkg_offset = i * 7;
        // === 新协议适配 START: 单个控制分包与新版单轴控制报文保持一致 ===
        data[pkg_offset + 0] = control_byte; // 控制位：ENABLE=1、BRAKE=1、MODE=CSP位置模式
        data[pkg_offset + 1] = (raw_position_commands_[i] >> 8) & 0xFF; // 位置高字节
        data[pkg_offset + 2] = raw_position_commands_[i] & 0xFF;        // 位置低字节
        data[pkg_offset + 3] = 0x00; // 目标参数2，CSP模式下不使用
        data[pkg_offset + 4] = 0x00;
        data[pkg_offset + 5] = 0x00; // 目标前馈参数，CSP模式下不使用
        data[pkg_offset + 6] = 0x00;
        // === 新协议适配 END ===
    }

    // 填充56-63字节：电机ID
    for (size_t i = 0; i < motor_ids_.size(); ++i) {
        data[56 + i] = motor_ids_[i];
    }

    // 构造并发送CAN FD帧
    struct canfd_frame frame;
    memset(&frame, 0, sizeof(frame));
    frame.can_id = static_cast<canid_t>(MULTI_CTRL_ID);
    frame.len = CANFD_MAX_LEN;
    memcpy(frame.data, data, CANFD_MAX_LEN);
    if (::write(can_socket_, &frame, sizeof(frame)) != sizeof(frame)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Multi-motor command failed: %s", strerror(errno));
        return false;
    }
    
    // 第一次发送后更新标志
    if (is_first_command_) {
        RCLCPP_INFO(get_node()->get_logger(), "Sent first CSP command with control byte 0x%02X", control_byte);
        is_first_command_ = false;
    }

    return true;
}

// === 读取电机状态（非阻塞读取+缓存所有反馈）+ 错误处理 ===
bool JxHardware::readMotorStates(bool strict_check) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    // 创建临时映射表存储最新反馈
    std::unordered_map<uint8_t, canfd_frame> feedback_map;
    // 存储错误帧的映射表
    std::unordered_map<uint8_t, canfd_frame> error_frames_map;

    struct canfd_frame frame;

    // strict_check（仅 on_activate 首次读）：同步帧发出后反馈可能尚未到达，非阻塞 read 会立刻空返回。
    // 在此模式下轮询等待收齐所有电机反馈；正常运行 read(false) 仍只 drain 一次，不拖 CM 周期。
    const auto strict_deadline =
        strict_check ? (std::chrono::steady_clock::now() + std::chrono::milliseconds(200))
                     : std::chrono::steady_clock::now();

    for (;;) {
        // 读取当前 RX 队列中所有可用帧（非阻塞，无数据即退出内层循环）
        while (true) {
            ssize_t nbytes = ::read(can_socket_, &frame, sizeof(frame));
            if (nbytes <= 0) {
                if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                          1000, "CAN read error: %s", strerror(errno));
                }
                break;
            }

            // 检查是否是目标电机的反馈帧 (ID: 0x300+执行器ID)
            if (frame.can_id >= SINGLE_FEEDBACK_BASE && frame.can_id < SINGLE_FEEDBACK_BASE + 256) {
                uint8_t motor_id = frame.can_id - SINGLE_FEEDBACK_BASE;
                if (std::find(motor_ids_.begin(), motor_ids_.end(), motor_id) != motor_ids_.end()) {
                    feedback_map[motor_id] = frame;
                }
            } else if (frame.can_id >= 0x80 && frame.can_id < 0x80 + 256) {
                uint8_t motor_id = frame.can_id - 0x80;
                if (std::find(motor_ids_.begin(), motor_ids_.end(), motor_id) != motor_ids_.end()) {
                    error_frames_map[motor_id] = frame;
                    parseAndReportEmergencyFrame(motor_id, frame);
                    running_ = false;
                    return false;
                }
            }
        }

        if (!strict_check) {
            break;
        }
        if (feedback_map.size() >= motor_ids_.size()) {
            break;
        }
        if (std::chrono::steady_clock::now() >= strict_deadline) {
            break;
        }
        struct pollfd pfd = {};
        pfd.fd = can_socket_;
        pfd.events = POLLIN;
        (void)::poll(&pfd, 1, 2);
    }

    if(feedback_map.size() != motor_ids_.size() && strict_check) {
        if (error_pub_) {
            std_msgs::msg::Int64 msg;
            msg.data = static_cast<int64_t>(0x300200);
            error_pub_->publish(msg);
            RCLCPP_INFO(get_node()->get_logger(), "Published hardware error: 0x%06X", 0x300200);
        }

        RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                            1000, "feedback_map size is %zu, motor ids size is: %zu", 
                            feedback_map.size(), motor_ids_.size());
        return false;
    }

    if (strict_check && locked_feedback_len_ == 0 && !feedback_map.empty()) {
        const uint8_t first_len = feedback_map.begin()->second.len;
        for (const auto& item : feedback_map) {
            if (item.second.len != first_len) {
                RCLCPP_ERROR(get_node()->get_logger(),
                             "Strict check failed: inconsistent feedback frame lengths (%u vs %u)",
                             first_len, item.second.len);
                running_ = false;
                return false;
            }
        }
        if (first_len != 7 && first_len != 12) {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Strict check failed: unsupported feedback frame length %u (expected 7 or 12)",
                         first_len);
            running_ = false;
            return false;
        }
        locked_feedback_len_ = first_len;
        RCLCPP_INFO(get_node()->get_logger(),
                    "Locked feedback frame length to %u bytes", locked_feedback_len_);
    }

    // 处理缓存的反馈数据
    for (size_t i = 0; i < motor_ids_.size(); ++i) {
        uint8_t id = motor_ids_[i];
        auto it = feedback_map.find(id);
        
        if (it != feedback_map.end()) {
            const canfd_frame& frame = it->second;
            if (locked_feedback_len_ > 0 && frame.len != locked_feedback_len_) {
                RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                   1000, "Feedback for motor %d frame length changed: %d (expected %u)",
                                   id, frame.len, locked_feedback_len_);
                running_ = false;
                return false;
            }

            const uint8_t protocol_len = (locked_feedback_len_ > 0) ? locked_feedback_len_ : frame.len;
            if (protocol_len == 12) {
                if (frame.len < 12) {
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                       1000, "Feedback for motor %d has insufficient data length: %d (<12)",
                                       id, frame.len);
                    continue;
                }
                int16_t raw_pos = (frame.data[0] << 8) | frame.data[1];
                double angle_deg = int16ToAngle(raw_pos);
                joint_positions_[i] = angle_deg * M_PI / 180.0;

                int16_t raw_vel = (frame.data[2] << 8) | frame.data[3];
                joint_velocities_[i] = raw_vel * 2 * M_PI / 60.0;

                int16_t raw_current = (frame.data[4] << 8) | frame.data[5];
                joint_efforts_[i] = static_cast<double>(raw_current); // 新协议反馈Iq电流，单位mA
                uint16_t error_code =(static_cast<uint16_t>(frame.data[6]) << 8) | frame.data[7];
                // uint16_t error_code = frame.data[6] | (static_cast<uint16_t>(frame.data[7]) << 8);
                uint8_t mode_feedback = frame.data[10];
                uint8_t status_byte = frame.data[11];
                bool enable = (status_byte & 0x80) != 0;
                bool error = (status_byte & 0x20) != 0 || error_code != 0;

                if (!enable) {
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                       5000, "Motor %d is not enabled", id);
                }
                if (mode_feedback != 0x03) {
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                        5000, "Motor %d mode feedback is 0x%02X, expected CSP(0x03)",
                                        id, mode_feedback);
                }
                if (error) {
                    if (error_code != 0) {
                        parseAndReportErrorCode(id, error_code, "feedback frame");
                    }
                    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                        1000, "Motor %d has error, error code: 0x%04X, status: 0x%02X",
                                        id, error_code, status_byte);
                    running_ = false;
                    return false;
                }
            } else if (protocol_len == 7) {
                if (frame.len < 7) {
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                       1000, "Feedback for motor %d has insufficient data length: %d (<7)",
                                       id, frame.len);
                    continue;
                }
                int16_t raw_pos = (frame.data[0] << 8) | frame.data[1];
                double angle_deg = int16ToAngle(raw_pos);
                joint_positions_[i] = angle_deg * M_PI / 180.0;

                int16_t raw_vel = (frame.data[2] << 8) | frame.data[3];
                joint_velocities_[i] = raw_vel * 2 * M_PI / 60.0;

                joint_efforts_[i] = 0.0;
                uint8_t status_byte = frame.data[6];
                bool enable = (status_byte & 0x20) != 0;
                bool error = (status_byte & 0x08) != 0;

                if (!enable) {
                    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                       5000, "Motor %d is not enabled", id);
                }
                if (error) {
                    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                        1000, "Motor %d has error, error code: 0x%02X", id, status_byte);
                    running_ = false;
                    return false;
                }
            } else {
                RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                    1000, "Unsupported feedback protocol length %u for motor %d",
                                    protocol_len, id);
                running_ = false;
                return false;
            }
        } else {
            RCLCPP_DEBUG_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                                1000, "No feedback for motor %d", id);
        }
    }

    return true;
}

// === 新协议适配 START: 解析并发布新版16bit错误码 ===
void JxHardware::parseAndReportErrorCode(uint8_t motor_id, uint16_t error_code_raw, const std::string& source) {
    std::vector<std::string> error_messages;
    bool any_error = false;

    struct ErrorBitMap {
        uint16_t bit;        // 新协议故障位
        uint16_t fault_code; // 故障码低16位

        const char* message;
    };

    std::vector<ErrorBitMap> error_map = {
        {0x0001, 0x0001, "过压"},
        {0x0002, 0x0002, "欠压"},
        {0x0004, 0x0003, "过温"},
        {0x0008, 0x0004, "堵转"},
        {0x0010, 0x0005, "过载"},
        {0x0020, 0x0006, "速度跟踪误差过大"},
        {0x0040, 0x0007, "正限位保护"},
        {0x0080, 0x0008, "负限位保护"},
        {0x0100, 0x0009, "输出端编码器异常"},
        {0x0200, 0x000A, "位置跃迁过大"},
        {0x0400, 0x000B, "电流采样错误"},
        {0x0800, 0x000C, "电流跟踪误差超差"},
        {0x1000, 0x000D, "位置跟踪误差过大"},
    };

    // 遍历映射表，检测每个错误位
    for (const auto& mapping : error_map) {
        if (error_code_raw & mapping.bit) {
            any_error = true;

            // 组装错误码：0x3 << 24 | (motor_id << 16) | fault_code
            uint32_t error_code = (0x3 << 24) | (motor_id << 16) | mapping.fault_code;

            // 发布错误
            if (error_pub_) {
                std_msgs::msg::Int64 msg;
                msg.data = static_cast<int64_t>(error_code);
                error_pub_->publish(msg);
                RCLCPP_INFO(get_node()->get_logger(), "Published hardware error: 0x%06X", error_code);
            }

            error_messages.push_back(mapping.message);
        }
    }

    // 如果检测到紧急帧但没有任何已知错误位，发布未知错误（0x300100）
    if (!any_error) {
        uint32_t error_code = (0x3 << 24) | (motor_id << 16) | 0x0100; // 未知错误
        if (error_pub_) {
            std_msgs::msg::Int64 msg;
            msg.data = static_cast<int64_t>(error_code);
            error_pub_->publish(msg);
            RCLCPP_WARN(get_node()->get_logger(), "Published unknown hardware error: 0x%06X", error_code);
        }
        error_messages.push_back("未知错误");
    }

    if (!error_messages.empty()) {
        std::string error_str = "Motor " + std::to_string(motor_id) + " " + source + " errors: ";
        for (size_t i = 0; i < error_messages.size(); ++i) {
            error_str += error_messages[i];
            if (i < error_messages.size() - 1) {
                error_str += ", ";
            }
        }
        RCLCPP_ERROR(get_node()->get_logger(), "%s (raw: 0x%04X, SEVERE)", error_str.c_str(), error_code_raw);
    }
}
// === 新协议适配 END ===

// === 解析并报告紧急错误帧 ===
void JxHardware::parseAndReportEmergencyFrame(uint8_t motor_id, const canfd_frame& frame) {
    // 确保数据长度足够
    if (frame.len < 2) {
        RCLCPP_WARN(get_node()->get_logger(),
                   "Emergency frame for motor %d has insufficient data length: %d",
                   motor_id, frame.len);
        return;
    }

    if (locked_feedback_len_ == 7) {
        uint8_t error_byte0 = frame.data[0];
        uint8_t error_byte1 = frame.data[1];

        std::vector<std::string> error_messages;
        bool any_error = false;

        struct ErrorBitMap {
            uint8_t byte;
            uint8_t bit;
            uint16_t fault_code;
        };

        std::vector<ErrorBitMap> error_map = {
            {0, 0x80, 0x0001}, // 负限位保护
            {0, 0x40, 0x0002}, // 正限位保护
            {0, 0x20, 0x0003}, // 超过最大速度
            {0, 0x10, 0x0004}, // 过载
            {0, 0x08, 0x0005}, // 堵转
            {0, 0x04, 0x0006}, // 过温
            {0, 0x02, 0x0007}, // 欠压
            {0, 0x01, 0x0008}, // 过压
            {1, 0x08, 0x0009}, // CAN通信故障
            {1, 0x04, 0x000A}, // 相电流采样故障
            {1, 0x02, 0x000B}, // 位置跃迁过大故障
            {1, 0x01, 0x000C}  // 绝对值编码器故障
        };

        for (const auto& mapping : error_map) {
            uint8_t byte = (mapping.byte == 0) ? error_byte0 : error_byte1;
            if (byte & mapping.bit) {
                any_error = true;
                uint32_t error_code = (0x3 << 24) | (motor_id << 16) | mapping.fault_code;
                if (error_pub_) {
                    std_msgs::msg::Int64 msg;
                    msg.data = static_cast<int64_t>(error_code);
                    error_pub_->publish(msg);
                    RCLCPP_INFO(get_node()->get_logger(), "Published hardware error: 0x%06X", error_code);
                }
                switch (mapping.fault_code) {
                    case 0x0001: error_messages.push_back("负限位保护"); break;
                    case 0x0002: error_messages.push_back("正限位保护"); break;
                    case 0x0003: error_messages.push_back("超过最大速度"); break;
                    case 0x0004: error_messages.push_back("过载"); break;
                    case 0x0005: error_messages.push_back("堵转"); break;
                    case 0x0006: error_messages.push_back("过温"); break;
                    case 0x0007: error_messages.push_back("欠压"); break;
                    case 0x0008: error_messages.push_back("过压"); break;
                    case 0x0009: error_messages.push_back("CAN通信故障"); break;
                    case 0x000A: error_messages.push_back("相电流采样故障"); break;
                    case 0x000B: error_messages.push_back("位置跃迁过大故障"); break;
                    case 0x000C: error_messages.push_back("绝对值编码器故障"); break;
                }
            }
        }

        if (!any_error) {
            uint32_t error_code = (0x3 << 24) | (motor_id << 16) | 0x0100;
            if (error_pub_) {
                std_msgs::msg::Int64 msg;
                msg.data = static_cast<int64_t>(error_code);
                error_pub_->publish(msg);
                RCLCPP_WARN(get_node()->get_logger(), "Published unknown hardware error: 0x%06X", error_code);
            }
            error_messages.push_back("未知错误");
        }

        if (!error_messages.empty()) {
            std::string error_str = "Motor " + std::to_string(motor_id) + " emergency errors: ";
            for (size_t i = 0; i < error_messages.size(); ++i) {
                error_str += error_messages[i];
                if (i < error_messages.size() - 1) {
                    error_str += ", ";
                }
            }
            RCLCPP_ERROR(get_node()->get_logger(), "%s (SEVERE)", error_str.c_str());
        }
        return;
    }

    uint16_t error_code_raw = frame.data[0] | (static_cast<uint16_t>(frame.data[1]) << 8);
    parseAndReportErrorCode(motor_id, error_code_raw, "emergency frame");
}

// === 控制线程：周期性发送多控帧 ===
void JxHardware::controlLoop() {
    RCLCPP_INFO(get_node()->get_logger(), "Control thread started (period: %.2f ms)", control_period_ms_);
    auto period = std::chrono::microseconds(static_cast<int>(control_period_ms_ * 1000));
    auto next_time = std::chrono::steady_clock::now() + period;

    while (running_) {
        sendMultiMotorCommand();
        
        // 精确睡眠到下一个时间点
        std::this_thread::sleep_until(next_time);
        next_time += period;
        
        // 防止累积误差
        auto now = std::chrono::steady_clock::now();
        if (next_time < now) {
            // 如果落后了，调整到下个周期
            next_time = now + period;
    }
}
    RCLCPP_INFO(get_node()->get_logger(), "Control thread stopped");

} // namespace juxie_ros2_control

// 导出插件
PLUGINLIB_EXPORT_CLASS(juxie_ros2_control::JxHardware, hardware_interface::SystemInterface)
}
