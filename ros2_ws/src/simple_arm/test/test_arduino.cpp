#include <cstdlib>
#include <thread>
#include <chrono>
#include <iostream> // For std::cout and std::cerr

#include <gtest/gtest.h>

#include "arduino.hpp"

class QgpTest : public ::testing::Test
{
protected:
  // This function is called before each test in this fixture
  void SetUp() override
  {
    qgp_ = std::make_unique<Qgp>();
    std::cout << "ArduinoTest Setup QGP" << std::endl;
    const char* port_c_str = std::getenv("QGP_PORT");
    if (port_c_str != nullptr) {
      // Convert the C-style string to a C++ std::string for easier manipulation.
      std::string port = port_c_str;
      qgp_->setup(port, "9600", "100");
    } else {
      qgp_->setup("/dev/ttyUSB0", "9600", "100");
    }

    std::cout << "ArduinoTest Connect QGP" << std::endl;
    qgp_->connect();
    qgp_->home();
  }

  // This function is called after each test in this fixture
  void TearDown() override
  {
    qgp_->disconnect();
    qgp_.reset(); // Ensure the unique_ptr releases memory
  }

  std::unique_ptr<Qgp> qgp_;
};

// Test case for the constructor and initial state
TEST_F(QgpTest, Move)
{
  double s0, s1, s2, s3, s4, s5; 
  bool alarmed;

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  // maximum 170, QGP does not repond to larger values like 175 or 180 for my MG90S
  // in addition, MG90S claims speed of 60 degree/0.1sec, but there might be more setup time
  EXPECT_TRUE(qgp_->move_servo("S0", 160, 3000)); 
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  qgp_->status(s0, s1, s2, s3, s4, s5);
  EXPECT_FALSE(alarmed);
  EXPECT_DOUBLE_EQ(s0, 170);

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_TRUE(qgp_->move_servo("S0", 0, 3000)); 
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  qgp_->status(s0, s1, s2, s3, s4, s5);
  EXPECT_FALSE(alarmed);
  EXPECT_DOUBLE_EQ(s0, 0);

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_TRUE(qgp_->move_servo("S0", 78, 3000)); 
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  qgp_->status(s0, s1, s2, s3, s4, s5);
  EXPECT_FALSE(alarmed);
  EXPECT_DOUBLE_EQ(s0, 90);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

// Main function to run all tests
int main(int argc, char ** argv)
{
  // gtest initialization
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
