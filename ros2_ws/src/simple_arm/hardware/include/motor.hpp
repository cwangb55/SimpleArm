#ifndef SIMPLE_ARM_MOTOR_HPP
#define SIMPLE_ARM_MOTOR_HPP

#include <string>

class Motor
{
  public:
    // configuration
    std::string name_ = "";
    double min_ = 0; // degree
    double max_ = 160; // degree, though servo motor claims to be 180 degree, often can only control it to 170 degree. To play safe, set to 160.
    double shift_ = 0; // degree, at home (0 in RViz or JointStatePublisher)
    double resolution_ = 0.125; // degree, to reduce text string command size
    double scale_ = 0; // ROS2 uses radian in command and status, scale it from degree in Arduino (=pi/180)

    // state
    double cmd_ = 0; // degree, after encoding from radian (and shift)
    double pos_ = 0; // degree, before decoding into radian

    Motor() = default;
    
    // min, max and shift in angles, as required by servo motor Arduino code
    // scale convert ROS command (in radian) to degree
    // resolution in degree to check whether we need to write servo motor command (only if changed)
    inline void setup(const std::string &name, double min, double max, double shift, double resolution, double scale)
    {
      name_ = name;
      min_ = min;
      max_ = max;
      shift_ = shift;
      resolution_ = resolution;
      scale_ = scale;
    }

    inline double encode_cmd(double cmd) {
      cmd_ = cmd * scale_ + shift_;
      return cmd_;
    }
    
    inline double decode_pos()
    {
      return (pos_ - shift_) / scale_;
    }

    inline bool changed(double cmd)
    {
      cmd = cmd * scale_ + shift_;
      return cmd - pos_ >= resolution_ || pos_ - cmd >= resolution_;
    }

    inline const std::string str() const {
        std::stringstream ss;
        ss << name_ << " cmd=" << cmd_ << " pos=" << pos_;
        return ss.str();
    }
};


#endif // SIMPLE_ARM_MOTOR_HPP