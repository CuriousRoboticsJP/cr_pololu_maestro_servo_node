#ifndef __POLOLU_MAESTRO_H
#define __POLOLU_MAESTRO_H

#include "usb_device.h"

class MaestroProtocol
{
public:
  // These are the values to put in to bRequest when making a setup packet
  // for a control transfer to the Maestro.
  enum Request
  {
    REQUEST_GET_PARAMETER = 0x81,
    REQUEST_SET_PARAMETER = 0x82,
    REQUEST_GET_VARIABLES = 0x83,
    REQUEST_SET_SERVO_VARIABLE = 0x84,     // (also clears the serial timeout timer)
    REQUEST_SET_TARGET = 0x85,             // (also clears the serial timeout timer)
    REQUEST_CLEAR_ERRORS = 0x86,           // (also clears the serial timeout timer)
    REQUEST_REINITIALIZE = 0x90,
    REQUEST_ERASE_SCRIPT = 0xA0,
    REQUEST_WRITE_SCRIPT = 0xA1,
    REQUEST_SET_SCRIPT_DONE = 0xA2,     // value.low.b is 0 for go, 1 for stop, 2 for single-step
    REQUEST_RESTART_SCRIPT_AT_SUBROUTINE = 0xA3,
    REQUEST_RESTART_SCRIPT_AT_SUBROUTINE_WITH_PARAMETER = 0xA4,
    REQUEST_RESTART_SCRIPT = 0xA5,
    REQUEST_START_BOOTLOADER = 0xFF
  };


  /// Represents the variables that can be read from
  /// a Micro Maestro or Mini Maestro using REQUEST_GET_VARIABLES,
  /// excluding channel information, the stack, and the call stack.
  struct MaestroVariables
  {
    /// The number of values on the data stack (0-32).  A value of 0 means the stack is empty.
    uint8_t stackPointer;

    /// The number of return locations on the call stack (0-10).  A value of 0 means the stack is empty.
    uint8_t callStackPointer;

    /// The error register.  Each bit stands for a different error (see uscError).
    /// If the bit is one, then it means that error occurred some time since the last
    /// GET_ERRORS serial command or CLEAR_ERRORS USB command.
    uint16_t errors;

    /// The address (in bytes) of the next bytecode instruction that will be executed.
    uint16_t programCounter;

    /// 0 = script is running.
    /// 1 = script is done.
    /// 2 = script will be done as soon as it executes one more instruction
    ///     (used to implement step-through debugging features)
    uint8_t scriptDone;

    /// The performance flag register.  Each bit represents a different flag.
    /// If it is 1, then it means that the flag occurred some time since the last
    /// getVariables request.  This register is always 0 for the Micro Maestro
    /// because performance flags only apply to the Mini Maestros.
    uint8_t performanceFlags;

    // NOTE: after these variables, 6 copies of servoSetting follow on the Micro Maestro.
  };


  /// Represents the current status of a channel.
  struct ServoStatus
  {
    uint16_t position;
    uint16_t target;
    uint16_t speed;
    uint8_t acceleration;
  };

};

class MaestroDevice: public USB_Device
{
public:
  enum class ProductID: uint16_t
  {
    Maestro_6ch = 0x89,      // Maestro 6-channel
    Maestro_12ch = 0x8A,     // Maestro 12-channel
    Maestro_18ch = 0x8B,     // Maestro 18-channel
  };

  static const uint16_t VendorID = 0x1FFB;       // Pololu Corporation

  // Pulse widths in microseconds for command 0.0 and 1.0
  static const uint16_t DefaultServoMinUs = 992;
  static const uint16_t DefaultServoMaxUs = 2000;

  static MaestroDevice * Open(
    MaestroDevice::ProductID productID = MaestroDevice::ProductID::Maestro_6ch,
    const char * serial = NULL);

  bool InitializeServos();

  bool SetPosition(uint8_t servo, uint16_t position);

  bool GetServoStatus(MaestroProtocol::ServoStatus * servoStatus);

  bool ResetErrors();

  double ConvertToJointPosition(uint16_t position);

  uint16_t ConvertToPWMPosition(double position);

  MaestroDevice::ProductID GetProductID() {return this->productID;}

  int GetServoCount() {return this->servoCount;}

  uint16_t GetServoMinUs() {return this->servoMin;}

  uint16_t GetServoMaxUs() {return this->servoMax;}

protected:
  MaestroDevice();

  MaestroDevice::ProductID productID;
  uint servoCount;
  uint16_t servoMin;
  uint16_t servoMax;

};

#endif
