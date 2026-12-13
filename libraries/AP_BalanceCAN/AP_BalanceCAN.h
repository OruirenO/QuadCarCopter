#pragma once

#include <AP_CANManager/AP_CANDriver.h>
#include <AP_EFI/AP_EFI_Currawong_ECU.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Param/AP_Param.h>

class AP_BalanceCAN : public AP_CANDriver {
public:
  AP_BalanceCAN() {
    if (_singleton != nullptr) {
      // it's an error to get here.  But I don't want to include
      // AP_HAL here
      return;
    }
    _singleton = this;
  }

  /* Do not allow copies */
  CLASS_NO_COPY(AP_BalanceCAN);

  static const struct AP_Param::GroupInfo var_info[];

  // initialize PiccoloCAN bus
  void init(uint8_t driver_index, bool enable_filters) override;
  bool add_interface(AP_HAL::CANIface *can_iface) override;

  struct MotorSpeed {
    int16_t rpm;
    bool fresh;
  };

  void getMotorSpeeds(MotorSpeed (&speeds)[4]);

  int16_t getSpeed(uint8_t id) {
    WITH_SEMAPHORE(_motor_sem);
    return motor_feedback[id].rpm;
  }

  void setCurrent(uint8_t id, int16_t current) {
    WITH_SEMAPHORE(_motor_sem);
    target_current[id] = current;
  }

  void setCurrents(const int16_t (&currents)[4]);

  int16_t getCurrent(uint8_t id) {
    WITH_SEMAPHORE(_motor_sem);
    return target_current[id];
  }

  bool write_frame(AP_HAL::CANFrame &out_frame, uint64_t timeout);

  void update();

  static AP_BalanceCAN *get_balancecan(uint8_t driver_index);

  static AP_BalanceCAN *get_singleton() { return _singleton; }

private:
  static AP_BalanceCAN *_singleton;

  /*CAN发送或是接收的ID*/
  typedef enum {
    CAN_2006Moto_ALL_ID = 0x200,
    CAN_2006Moto1_ID = 0x201,
    CAN_2006Moto2_ID = 0x202,
    CAN_2006Moto3_ID = 0x203,
    CAN_2006Moto4_ID = 0x204,
  } CAN_Message_ID;

  AP_Int8 _num_poles;

  AP_HAL::CANIface *_can_iface = nullptr;
  uint8_t _driver_index;
  bool _initialized = false;
  char _thread_name[16];

  bool read_frame(AP_HAL::CANFrame &recv_frame, uint64_t &timestamp_us, uint64_t timeout);
  void handle_moto_measure(const AP_HAL::CANFrame &frame, uint8_t id, uint64_t timestamp_us);
  bool send_current(const int16_t d1, const int16_t d2, const int16_t d3,
                    const int16_t d4);

  struct MotorFeedback {
    uint64_t timestamp_us;
    int16_t rpm;
    bool received;
  };

  HAL_Semaphore _motor_sem;
  int16_t target_current[4]{};
  MotorFeedback motor_feedback[4]{};
  uint8_t send_current_buffer[8];
};

namespace AP {
AP_BalanceCAN *balanceCAN();
};
