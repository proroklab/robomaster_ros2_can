# RoboMaster Communication Library

A production-ready C++ library for communicating with DJI RoboMaster robots over CAN bus.

## Features

- **CAN Communication**: Clean C++ iostream interface over Linux SocketCAN
- **Protocol Layer**: Complete RoboMaster protocol implementation with CRC validation
- **DDS System**: Data Distribution Service for subscribing to robot sensor data
- **Robot Control**: Chassis movement, LED control, and sensor data access
- **Type Safety**: Template-based serialization and type-safe subscriptions
- **Thread Safety**: Proper RAII and managed background threads

## Building

```bash
mkdir build && cd build
cmake ..
make -j$(nproc)
```

## Installation

```bash
make install
```

Or specify a custom prefix:
```bash
cmake -DCMAKE_INSTALL_PREFIX=/usr/local ..
make install
```

## Usage

### Basic Robot Control

```cpp
#include <robomaster/robomaster.hpp>

int main() {
    // Create CAN interface
    auto can = robomaster::can_streambuf("can0", 0x201);
    std::iostream io(&can);
    
    // Initialize chassis controller
    robomaster::command::chassis chassis(io);
    
    // Set work mode and send commands
    chassis.send_workmode(1);
    chassis.send_wheel_speed(100, 0, 0, 0);  // Move forward
    
    return 0;
}
```

### Sensor Data Subscription

```cpp
#include <robomaster/robomaster.hpp>

void on_imu_data(const robomaster::dds::metadata& meta, 
                 const robomaster::dds::imu& imu_data) {
    std::cout << "IMU: " << imu_data.gyr_x << ", " 
              << imu_data.gyr_y << ", " << imu_data.gyr_z << std::endl;
}

int main() {
    auto can_in = robomaster::can_streambuf("can0", 0x202);
    auto can_out = robomaster::can_streambuf("can0", 0x201);
    std::iostream in(&can_in);
    std::iostream out(&can_out);
    
    robomaster::dds::dds dds_client(in, out);
    
    // Subscribe to IMU data at 50Hz
    dds_client.subscribe(std::function<void(const robomaster::dds::metadata&, 
                                           const robomaster::dds::imu&)>(on_imu_data), 50);
    
    // Keep running
    std::this_thread::sleep_for(std::chrono::seconds(10));
    return 0;
}
```

## Available Sensor Types

- `attitude`: Roll, pitch, yaw
- `wheel_encoders`: RPM, encoder values, timers, states
- `imu`: Accelerometer and gyroscope data
- `battery`: Voltage, temperature, current, percentage
- `velocity`: Global and body frame velocities

## Examples

See the `examples/` directory for complete working examples:
- `run_vel.cpp`: Basic robot movement
- `read_enc.cpp`: Multi-sensor data subscription

## Using in Your Project

### With CMake

```cmake
find_package(robomaster_comm REQUIRED)
target_link_libraries(your_target robomaster::robomaster_comm)
```

### Manual Linking

```bash
g++ -std=c++17 your_code.cpp -lrobomaster_comm -lpthread
```

## Requirements

- C++17 compiler
- Linux with SocketCAN support
- CMake 3.16+
- pthread library

## Error Handling

The library uses exceptions for error handling:
- `robomaster::can_error`: CAN socket operations
- `robomaster::protocol_error`: Protocol parsing/validation
- Standard exceptions: Invalid arguments, system errors

## Thread Safety

- Each `dds` instance manages its own background thread
- Automatic cleanup on destruction
- Thread-safe shutdown via `stop()` method
- Individual CAN connections are not thread-safe (by design)

## License

[Add your license here]
