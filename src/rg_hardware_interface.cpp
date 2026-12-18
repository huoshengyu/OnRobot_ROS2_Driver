#include <chrono>
#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "onrobot_driver/rg_hardware_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rg_hardware_interface
{

    RGHardwareInterface::RGHardwareInterface()
        : finger_width_state_(0.0),
          finger_width_velocity_(0.0),
          finger_width_command_(0.0),
          port_(502),
          worker_running_(false),
          io_ok_(true),
          consecutive_errors_(0),
          command_pending_(false),
          has_queued_command_(false),
          queued_command_(0.0),
          last_sent_command_(0.0),
          latest_width_(0.0),
          steady_clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME))
    {
    }

    RGHardwareInterface::~RGHardwareInterface()
    {
        stopWorker();
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_init(const hardware_interface::HardwareInfo &info)
    {
        if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        // Retrieve the gripper type from the hardware parameters.
        if (info.hardware_parameters.find("onrobot_type") != info.hardware_parameters.end())
        {
            onrobot_type_ = info.hardware_parameters.at("onrobot_type");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing onrobot_type parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (onrobot_type_ != "rg2" && onrobot_type_ != "rg6")
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Invalid onrobot_type: %s", onrobot_type_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        // Retrieve the connection type from the hardware parameters.
        if (info.hardware_parameters.find("connection_type") != info.hardware_parameters.end())
        {
            connection_type_ = info.hardware_parameters.at("connection_type");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing connection_type parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (connection_type_ == "tcp")
        {
            if (info.hardware_parameters.find("ip_address") != info.hardware_parameters.end() &&
                info.hardware_parameters.find("port") != info.hardware_parameters.end())
            {
                ip_address_ = info.hardware_parameters.at("ip_address");
                try
                {
                    port_ = std::stoi(info.hardware_parameters.at("port"));
                }
                catch (const std::exception &e)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Invalid port parameter: %s", e.what());
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }
            else
            {
                RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing ip_address or port for TCP connection");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        else if (connection_type_ == "serial")
        {
            if (info.hardware_parameters.find("device") != info.hardware_parameters.end())
            {
                device_ = info.hardware_parameters.at("device");
            }
            else
            {
                RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing device parameter for Serial connection");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Unsupported connection_type: %s", connection_type_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (info.hardware_parameters.find("prefix") != info.hardware_parameters.end())
        {
            prefix_ = info.hardware_parameters.at("prefix");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing prefix parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }

        finger_width_state_ = 0.0;
        finger_width_velocity_ = 0.0;
        finger_width_command_ = 0.0;
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
    {
        stopWorker();
        try
        {
            if (connection_type_ == "tcp")
            {
                gripper_ = std::make_unique<RG>(onrobot_type_, ip_address_, port_);
            }
            else if (connection_type_ == "serial")
            {
                gripper_ = std::make_unique<RG>(onrobot_type_, device_);
            }

            float width = -1.0f;
            for (int attempt = 0; attempt < 3; ++attempt)
            {
                width = gripper_->getWidthWithOffset();
                if (width >= 0.0f)
                {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (width < 0.0f)
            {
                RCLCPP_ERROR(
                    rclcpp::get_logger("RGHardwareInterface"),
                    "Initial gripper width read failed after retries; aborting configure to avoid commanding 0.0m");
                gripper_.reset();
                return hardware_interface::CallbackReturn::ERROR;
            }
            finger_width_state_ = width;
            finger_width_velocity_ = 0.0;
            finger_width_command_ = finger_width_state_;

            std::lock_guard<std::mutex> lock(state_mutex_);
            latest_width_ = finger_width_state_;
            last_sent_command_ = finger_width_state_;
            queued_command_ = finger_width_state_;
            has_queued_command_ = false;
            command_pending_ = false;
            io_ok_ = true;
            consecutive_errors_ = 0;
            last_error_msg_.clear();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Failed to create RG instance: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_cleanup(const rclcpp_lifecycle::State &)
    {
        stopWorker();
        if (gripper_)
        {
            gripper_.reset();
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        has_queued_command_ = false;
        command_pending_ = false;
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
    {
        if (!gripper_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Cannot activate: gripper not configured");
            return hardware_interface::CallbackReturn::ERROR;
        }
        startWorker();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
    {
        stopWorker();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_shutdown(const rclcpp_lifecycle::State &)
    {
        stopWorker();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_error(const rclcpp_lifecycle::State &)
    {
        stopWorker();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    void RGHardwareInterface::startWorker()
    {
        stopWorker();
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            worker_running_ = true;
            io_ok_ = true;
            consecutive_errors_ = 0;
            last_error_msg_.clear();
        }
        worker_thread_ = std::thread(&RGHardwareInterface::workerLoop, this);
    }

    void RGHardwareInterface::stopWorker()
    {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!worker_running_)
            {
                if (worker_thread_.joinable())
                {
                    worker_thread_.join();
                }
                return;
            }
            worker_running_ = false;
        }
        worker_cv_.notify_all();
        if (worker_thread_.joinable())
        {
            worker_thread_.join();
        }
    }

    void RGHardwareInterface::workerLoop()
    {
        using namespace std::chrono_literals;
        while (true)
        {
            bool do_write = false;
            double target_width = 0.0;
            {
                std::unique_lock<std::mutex> lock(state_mutex_);
                worker_cv_.wait_for(lock, 20ms, [this]() { return !worker_running_ || command_pending_; });
                if (!worker_running_)
                {
                    break;
                }
                if (command_pending_)
                {
                    do_write = true;
                    target_width = queued_command_;
                }
            }

            bool cycle_ok = true;
            std::string cycle_err;

            if (do_write)
            {
                try
                {
                    gripper_->moveGripper(static_cast<float>(target_width));
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    last_sent_command_ = target_width;
                    // Clear pending only if no newer target was queued while Modbus write ran.
                    if (std::abs(queued_command_ - target_width) < 1e-6)
                    {
                        command_pending_ = false;
                    }
                }
                catch (const std::exception &e)
                {
                    cycle_ok = false;
                    cycle_err = std::string("Modbus write failed: ") + e.what();
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (std::abs(queued_command_ - target_width) < 1e-6)
                    {
                        command_pending_ = false;
                    }
                }
            }

            float width = -1.0f;
            if (cycle_ok)
            {
                try
                {
                    width = gripper_->getWidthWithOffset();
                    if (width < 0.0f)
                    {
                        cycle_ok = false;
                        cycle_err = "Modbus read returned invalid width";
                    }
                }
                catch (const std::exception &e)
                {
                    cycle_ok = false;
                    cycle_err = std::string("Modbus read failed: ") + e.what();
                }
            }

            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (cycle_ok)
                {
                    latest_width_ = static_cast<double>(width);
                    consecutive_errors_ = 0;
                    io_ok_ = true;
                    last_error_msg_.clear();
                }
                else
                {
                    ++consecutive_errors_;
                    last_error_msg_ = cycle_err;
                    if (consecutive_errors_ >= kMaxConsecutiveErrors)
                    {
                        io_ok_ = false;
                    }
                    else
                    {
                        RCLCPP_WARN_THROTTLE(
                            rclcpp::get_logger("RGHardwareInterface"),
                            *steady_clock_,
                            2000,
                            "Transient OnRobot Modbus error (%zu/%zu): %s",
                            consecutive_errors_,
                            kMaxConsecutiveErrors,
                            cycle_err.c_str());
                    }
                }
            }
        }
    }

    std::vector<hardware_interface::StateInterface> RGHardwareInterface::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(prefix_ + "finger_width", hardware_interface::HW_IF_POSITION, &finger_width_state_));
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(prefix_ + "finger_width", hardware_interface::HW_IF_VELOCITY, &finger_width_velocity_));
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> RGHardwareInterface::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        command_interfaces.emplace_back(
            hardware_interface::CommandInterface(prefix_ + "finger_width", hardware_interface::HW_IF_POSITION, &finger_width_command_));
        return command_interfaces;
    }

    hardware_interface::return_type RGHardwareInterface::read(const rclcpp::Time &,
                                                              const rclcpp::Duration &period)
    {
        if (!gripper_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Gripper not initialised");
            return hardware_interface::return_type::ERROR;
        }

        double width = 0.0;
        bool ok = false;
        std::string err;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            width = latest_width_;
            ok = io_ok_;
            err = last_error_msg_;
        }

        if (!ok)
        {
            RCLCPP_ERROR_THROTTLE(
                rclcpp::get_logger("RGHardwareInterface"),
                *steady_clock_,
                2000,
                "%s",
                err.empty() ? "OnRobot Modbus I/O error" : err.c_str());
            finger_width_velocity_ = 0.0;
            return hardware_interface::return_type::ERROR;
        }

        const double dt = period.seconds();
        finger_width_velocity_ = (dt > 1e-6) ? ((width - finger_width_state_) / dt) : 0.0;
        finger_width_state_ = width;
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type RGHardwareInterface::write(const rclcpp::Time &,
                                                               const rclcpp::Duration &)
    {
        if (!gripper_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Gripper not initialised");
            return hardware_interface::return_type::ERROR;
        }

        bool ok = false;
        bool notify = false;
        std::string err;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            ok = io_ok_;
            err = last_error_msg_;
            if (ok && (!has_queued_command_ || std::abs(finger_width_command_ - queued_command_) >= 1e-4))
            {
                queued_command_ = finger_width_command_;
                has_queued_command_ = true;
                command_pending_ = true;
                notify = true;
            }
        }

        if (notify)
        {
            worker_cv_.notify_one();
        }
        if (!ok)
        {
            RCLCPP_ERROR_THROTTLE(
                rclcpp::get_logger("RGHardwareInterface"),
                *steady_clock_,
                2000,
                "%s",
                err.empty() ? "OnRobot Modbus write error" : err.c_str());
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

} // namespace rg_hardware_interface

// Export the hardware interface as a plugin for ros2_control.
PLUGINLIB_EXPORT_CLASS(rg_hardware_interface::RGHardwareInterface, hardware_interface::SystemInterface)
