#ifndef SIMPLE_ARM_ARDUINO_HPP
#define SIMPLE_ARM_ARDUINO_HPP

#include <string>
#include <sstream>

#include "libserial/SerialPort.h"

class Arduino
{
  public:

    Arduino() = default;
    virtual void setup(const std::string &port_name, const std::string &baud_rate, const std::string timeout_ms);
    virtual bool connect();   
    virtual void disconnect();
    virtual bool home();

  protected:
    std::string port_name_;
    LibSerial::SerialPort port_; // e.g., "/dev/ttyUSB0"; for QiGuoPai DC motor driver (with servo motor, play station, and ultrasound range sensor)
    LibSerial::BaudRate baud_rate_;
    size_t timeout_ms_;
    std::string version_;

    void read(std::string& message);
    bool send(const std::string command, const size_t timeout_ms=5000, const size_t max_messag=20);
    bool wait_for_ok(const size_t timeout_ms=5000, const size_t max_messag=20);
};

class Qgp: public Arduino
{
  public:
    Qgp(){version_="Qgp 0.1 ['$' for help]\r\n";};

    bool move_servo(const std::string name, const double degree, const size_t timeout_ms=5000);
    bool move_servos(const double s0, const double s1, const double s2, const double s3, const double s4, const double s5, const size_t timeout_ms=5000);
    bool status(double& s0, double& s1, double& s2, double& s3, double& s4, double& s5);
};

#endif // SIMPLE_ARM_ARDUINO_HPP