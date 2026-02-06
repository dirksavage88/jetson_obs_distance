#include <cstdio>
#include <chrono>
#include <iostream>
#include <unistd.h>
#include <cmath>
#include "vl53l5cx_api.hpp"
#include "jetson_obs_distance.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class JetsonAvoidance :  public rclcpp::Node 
{

  public:
  explicit JetsonAvoidance() : Node("jetson_obs_distance")
  {
    // Declare parameter for i2c bus on jetson (usually 0, 1, or 7)
    this->declare_parameter("i2c_bus", 1);
    this->declare_parameter("channel", 0);
    this->declare_parameter("num_sensors", 8);
    
    // Default address tca9548a is 0xE0, or 224 in base 10
    this->declare_parameter("i2c_addr", 224);
    
    // Get the i2c bus
    _i2c_bus = this->get_parameter("i2c_bus").as_int();
    _num_sens = this->get_parameter("num_sensors").as_int();
    _channel = this->get_parameter("channel").as_int();
    
    std::string topic_name = "/tof_data";
    _frame_id = "laser_frame";
    
    _obs_distance_msg = this->create_publisher<sensor_msgs::msg::LaserScan>(topic_name, 10);
    
    _mux_address = this->get_parameter("i2c_addr").as_int();
    _sensor_address = 82;
    // I2C Multiplexer
    _tca9548a_ptr = std::make_unique<TCA9548A>(_i2c_bus, _mux_address);

    // configure the vl53lxx
    for(uint8_t i = 0; i < static_cast<uint8_t>(_num_sens); ++i) {
      _tca9548a_ptr->openChannel(i);
      SensorInit();
      _tca9548a_ptr->closeChannel(i);

    }
    
    // only create wall timer if sensor init was successful
    if(_return_status == 0) {
    
    	_timer = this->create_wall_timer(std::chrono::milliseconds(25), std::bind(&JetsonAvoidance::DistanceReadCB, this));
    }

  }

  private:

    void SensorInit(void);
    void DistanceReadCB(void);
    
    // Create publisher
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr _obs_distance_msg;
    
    // VL53L5CX configuration & results struct
    VL53L5CX_Configuration _config;
    VL53L5CX_ResultsData _results;
    // Create Timer
    rclcpp::TimerBase::SharedPtr _timer;
   
    std::unique_ptr<TCA9548A> _tca9548a_ptr;
    
  // Constants
    const uint16_t _OUT_OF_RANGE{401};
    
    // Member variables
    uint8_t _return_status{0};
    uint8_t _is_active{0};
    uint8_t _data_ready{0};
    uint8_t _init_retries{5};
    float _confidence_score{100};
    uint8_t _signal_qual[8];
    uint8_t _array_vertical_slice{31};
    uint8_t _zone_elements{8};
    uint16_t _sensor_address;
    int _mux_address;
    int _i2c_bus{1};
    int _num_sens{6};
    int _channel{0};
    std::string _frame_id{"laser_frame"};
};

void JetsonAvoidance::SensorInit()
{
  SensorState sensor_status = SensorState::Uninitialized;

  while(sensor_status != SensorState::InitComplete) {

    switch(sensor_status) {

      case SensorState::Uninitialized:
        _return_status = vl53l5cx_comms_init(&_config.platform, static_cast<char>(_i2c_bus), _sensor_address);

        if(_return_status != 0) {

          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX device not connected");
	  _return_status = 1;
	  // Exit and retry
          sensor_status = SensorState::Failure;
	  break;
	}

	sensor_status = SensorState::CommsInit;
	break;

      case SensorState::CommsInit:
        _return_status = vl53l5cx_is_alive(&_config, &_is_active);
        
        if(!_is_active || (_return_status != 0)) {
          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX device not responding");
	  // Exit and retry
          sensor_status = SensorState::Failure;
          break;
        }

        sensor_status = SensorState::CheckAlive;
        break;

      case SensorState::CheckAlive:
        _return_status |= vl53l5cx_init(&_config);
	      
	if(_return_status != 0){
          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX device init failed");
	  // Exit and retry
          sensor_status = SensorState::Failure;
          break;
	}

	sensor_status = SensorState::Init;
	break;

      case SensorState::Init:
        _return_status |= vl53l5cx_set_resolution(&_config, VL53L5CX_RESOLUTION_8X8);

        if(_return_status != 0) {
          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX resolution not set");
	  // Exit and retry
          sensor_status = SensorState::Failure;
        }
        sensor_status = SensorState::SetRes;
        break;
      
      // Set the sensor resolution (8x8)
      case SensorState::SetRes:
	// Set the ranging mode to continuous (VCSEL always on)
	_return_status |= vl53l5cx_set_ranging_mode(&_config, VL53L5CX_RANGING_MODE_CONTINUOUS);
	// Integration ignored if in continuous
        _return_status |= vl53l5cx_set_ranging_frequency_hz(&_config, 5);
        // Sharpener to delineate targets
	_return_status |= vl53l5cx_set_sharpener_percent(&_config, 2);
        if(_return_status != 0) {
          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX frequency not set");
	  // Exit and retry
          sensor_status = SensorState::Failure;
          break;
        }
        sensor_status = SensorState::SetFreq;
        break;
      
      // Set the sensor frequency
      case SensorState::SetFreq:
        _return_status |= vl53l5cx_start_ranging(&_config);
        if(_return_status != 0) {
          RCLCPP_ERROR(this->get_logger(), "ERROR: VL53L5CX ranging failed");
	  // Exit and retry
          sensor_status = SensorState::Failure;
          break;
        }
        sensor_status = SensorState::RangingActive;
        break;

      case SensorState::RangingActive:
          vl53l5cx_check_data_ready(&_config, &_data_ready);
          sensor_status = SensorState::InitComplete;
          RCLCPP_INFO(this->get_logger(), "VL53L5CX Init Complete");
          break;

      case SensorState::Failure:
        --_init_retries; 
	if(_init_retries == 0) {
          // Exit the main init loop
          return;
	}
	// Retry from the uninit state
	sensor_status = SensorState::Uninitialized;
	break;

    }// End switch

  }// End while

}

void JetsonAvoidance::DistanceReadCB() {
    sensor_msgs::msg::LaserScan obs;
    // px4_msgs::msg::ObstacleDistance obs;
    // Convert distance cm to meters
    int num_bins = 8 * _num_sens;
    uint8_t obstacle_array_indx = 0;
    const float cm_to_m = 0.01;

    // In 8x8 ranging mode the FoV is ~43 degrees, each of the 8 elements increment is 5 deg to divide by 360 evenly
    obs.angle_min = -0.35; //-20.0 degrees
    obs.angle_increment = 0.087; // 5 degrees (0.087 radians)
    obs.angle_max = obs.angle_min + (num_bins - 1) * obs.angle_increment;

    obs.scan_time = 0.5;
    obs.time_increment = 0.0;

    // Sensor limits in meters
    obs.range_min = 0.05;
    obs.range_max = 4.0;
    obs.ranges.resize(num_bins);
    obs.intensities.resize(num_bins);


    for(uint8_t i = 0; i < static_cast<uint8_t>(_num_sens); ++i) {
      _tca9548a_ptr->openChannel(i);
      uint16_t distance_val;
      uint8_t distance_indx = 0;

      vl53l5cx_check_data_ready(&_config, &_data_ready);


      // Set the distances outside of the sensor field of view as "unknown/not used"
      /*for (uint8_t i = _obs_array_offset; i < _obs_array_offset + 17; ++i){
        obs.ranges[i] = cm_to_m * static_cast<float>(_OUT_OF_RANGE);

      }*/
      // Collect ranging results array from the VL53L5CX

      if(_data_ready) {
        vl53l5cx_get_ranging_data(&_config, &_results);
        // Extract the middle row since this is a 3D rangefinder, but PX4 obstacle dist array is 2D
        for(int index = _array_vertical_slice; index > (_array_vertical_slice - _zone_elements); --index) {
          /* Slicing the 8x8 array in half, we roughly get 23-39 as the middle two rows.
            Start at lower slice since it is better to get a slightly upward distance upward
	    above the frame's horizon if we are pitched forward (and the SPAD array zones are
       	    flipped across X and Y axis, so lower SPAD slices detect objects physically higher)
          */
          distance_indx = _array_vertical_slice - index;

          // Determine the signal quality first, then read the ranging result (or set to UINT16_MAX)
          _signal_qual[distance_indx] = _results.target_status[VL53L5CX_NB_TARGET_PER_ZONE*index];

          switch(_signal_qual[distance_indx]) {

	    case 0:
	      _confidence_score = 25;
              RCLCPP_WARN(this->get_logger(), "Ranging not updated");
	      break;
          case 4:
	      _confidence_score = 50;
              RCLCPP_INFO(this->get_logger(), "Target consistency failed");
	      break;

            // Range valid.
            case 5:
	      _confidence_score = 100;
              RCLCPP_INFO(this->get_logger(), "Target detected");
	      break;

	    case 6:
	      _confidence_score = 50;
              RCLCPP_INFO(this->get_logger(), "Wrap around not performed");
	      break;

	    case 9:
	      _confidence_score = 50;
              RCLCPP_INFO(this->get_logger(), "Range valid with large pulse");
	      break;

	    // No previous target detected+range valid
	    case 10:
	      _confidence_score = 50;
              RCLCPP_INFO(this->get_logger(), "Range valid, no target detected previously");
	      break;

	    case 12:
	      _confidence_score = 50;
              RCLCPP_INFO(this->get_logger(), "Target blurred");
	      break;
	    // Ignore since if the target is removed from fov, the buffer will not be zeroed out = stale data
	    case 255:
	      _confidence_score = 25;
              RCLCPP_WARN(this->get_logger(), "No target detected");
	      break;

	    // Range quality invalid
	    default:
	      _confidence_score = 0;
              RCLCPP_WARN(this->get_logger(), "WARNING: Range quality invalid: %hhu", _signal_qual[distance_indx]);
	      break;

          } // End switch

          // Set to out of range if distance value returns invaild or inconsistent range
          if (_confidence_score < 50) {
      	    distance_val = _OUT_OF_RANGE;
          }
          else {
      	    distance_val = round(_results.distance_mm[VL53L5CX_NB_TARGET_PER_ZONE*index] * 0.1);
          }

          // Place the results in the array for this sensor's zones
          obs.ranges[distance_indx + obstacle_array_indx] = static_cast<float>(distance_val) * cm_to_m;
        } // End for


      } // End if

      _tca9548a_ptr->closeChannel(i);

      // Move to next sensor's section of the array (8 zones per sensor)
      obstacle_array_indx += 8;

    }// End for
    
    obs.header.stamp = this->get_clock()->now(); 
    obs.header.frame_id = _frame_id; 

    _obs_distance_msg->publish(obs);

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JetsonAvoidance>());
  rclcpp::shutdown();
  return 0;
}
