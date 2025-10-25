#include <string>
#include <sstream>
#include <thread>
#include <chrono>

#include "libserial/SerialPort.h"
#include "rclcpp/rclcpp.hpp" // For ROS 2 logging

#include "arduino.hpp"

rclcpp::Logger logger = rclcpp::get_logger("Arduino");

/*
Note that QGP Arudino is running ~/Learn/SimpleArm/Arudino/Qgp/Qgp.ino.
*/

void Arduino::setup(const std::string &port_name, const std::string &baud_rate, const std::string timeout_ms)
{
    port_name_ = port_name;
    if (baud_rate == "115200") {
        baud_rate_ = LibSerial::BaudRate::BAUD_115200;
    } else if (baud_rate == "57600") {
        baud_rate_ = LibSerial::BaudRate::BAUD_57600;
    } else if (baud_rate == "38400") {
        baud_rate_ = LibSerial::BaudRate::BAUD_38400;
    } else if (baud_rate == "19200") {
        baud_rate_ = LibSerial::BaudRate::BAUD_19200;
    } else {
        baud_rate_ = LibSerial::BaudRate::BAUD_9600;
    } 
    timeout_ms_ = std::stoul(timeout_ms);
}

bool Arduino::connect()
{
    port_.Open(port_name_);
    port_.SetBaudRate(baud_rate_);
    port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    port_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
    port_.SetParity(LibSerial::Parity::PARITY_NONE);
    port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
    std::string message;
    bool version_seen = false;
    while (true) { // ignore initial output; TODO: check version
        try {
            port_.ReadLine(message, (char)10, version_seen ? 1000 : 5000);
            // RCLCPP_INFO(logger, "%s connect got message: %s", port_name_.c_str(), message.c_str());
            if (message == version_) {
                version_seen = true;
            }
        } catch (const LibSerial::ReadTimeout& ex) {
            RCLCPP_WARN(logger, "%s connect timeout", port_name_.c_str());
            break;
        }
    }
    if (!version_seen) {
        port_.Close();
    }
    return version_seen;
}
    
void Arduino::disconnect()
{
    if (port_.IsOpen())
    {
        port_.Close();
    }
}

void Arduino::read(std::string& message)
{
    while (true) {
        try {
            port_.ReadLine(message, (char)10, 5000);
            // RCLCPP_INFO(logger, "%s read message: %s", port_name_.c_str(), message.c_str());
            if (message.length() > 0 && message != "\r" && message != "\n" && message != "\r\n") {
                break; // ignore empty lines
            }
        } catch (const LibSerial::ReadTimeout& ex) {
            RCLCPP_WARN(logger, "%s read timeout", port_name_.c_str());
            message = "timeout (1s)";
            break;
        }
    }
}
bool Arduino::wait_for_ok(const size_t timeout_ms, const size_t max_message)
{
    for (size_t i=0; i<max_message; i++) {
        std::string message;
        try {
            port_.ReadLine(message, (char)10, timeout_ms);
            // RCLCPP_INFO(logger, "%s read message: %s", port_name_.c_str(), message.c_str());
            if (message == "ok\r\n") {
                return true;
            }
        } catch (const LibSerial::ReadTimeout& ex) {
            RCLCPP_WARN(logger, "Wait for ok: %s read timeout", port_name_.c_str());
            return false;
        }
    }
    RCLCPP_WARN(logger, "Wait for ok: %s received maximum %ld messages", port_name_.c_str(), max_message);
    return false;
}
bool Arduino::send(const std::string command, const size_t timeout_ms, const size_t max_message)
{
    port_.Write(command);
    // RCLCPP_INFO(logger, "%s write command: %s", port_name_.c_str(), command.c_str());
    return wait_for_ok(timeout_ms, max_message);
}
bool Arduino::home()
{
    return send("$X\n") && send("$H\n", 60000);
}

bool Qgp::move_servo(const std::string name, const double degree,const size_t timeout_ms)
{
    std::string command = name + "=" + std::to_string(static_cast<int>(degree));
    return send(command, timeout_ms);
}

bool Qgp::move_servos(const double s0, const double s1, const double s2, const double s3, const double s4, const double s5, const size_t timeout_ms)
{
    std::string command = "S=" + std::to_string(static_cast<int>(s0)) + "," + std::to_string(static_cast<int>(s1)) + "," + std::to_string(static_cast<int>(s2)) + "," + 
        std::to_string(static_cast<int>(s3)) + "," + std::to_string(static_cast<int>(s4)) + "," + std::to_string(static_cast<int>(s5));
    return send(command, timeout_ms);
}

bool Qgp::status(double& s0, double& s1, double& s2, double& s3, double& s4, double& s5) // TODO: support dc motor encoder positions
{
    std::string command = "?\n";
    port_.Write(command);
    // RCLCPP_INFO(logger, "%s write command: %s", port_name_.c_str(), command.c_str());

    std::string message;
    read(message);
    bool ok = wait_for_ok();
    try {
        size_t start_pos = message.find("S0=");
        if (start_pos == std::string::npos) {
            return false;
        }
        size_t end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s0 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
        start_pos = message.find("S1=");
        if (start_pos == std::string::npos) {
            return false;
        }
        end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s1 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
        start_pos = message.find("S2=");
        if (start_pos == std::string::npos) {
            return false;
        }
        end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s2 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
        start_pos = message.find("S3=");
        if (start_pos == std::string::npos) {
            return false;
        }
        end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s3 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
        start_pos = message.find("S4=");
        if (start_pos == std::string::npos) {
            return false;
        }
        end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s4 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
        start_pos = message.find("S5=");
        if (start_pos == std::string::npos) {
            return false;
        }
        end_pos = message.find('|', start_pos);
        if (end_pos == std::string::npos) {
            return false;
        }
        s5 = std::stof(message.substr(start_pos+3, end_pos-start_pos-3));
    }
    catch (const std::invalid_argument& e) {
        // std::cerr << "Invalid number format in status string: " << e.what() << std::endl;
        return false;
    }
    catch (const std::out_of_range& e) {
        // std::cerr << "Number out of double range: " << e.what() << std::endl;
        return false;
    }
    return ok;
}