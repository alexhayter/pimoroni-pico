// Include MicroPython API.
#include "py/runtime.h"

/***** Constants *****/
 enum {
     MP_cw   = 0,
     MP_ccw  = 1
//     MP_X16  = 0b10,
//     MP_X64  = 0b11
 };

 enum {
     MP_normal  = 0b00,
     MP_low1  = 0b01,
     MP_low2  = 0b10,
     MP_low3 = 0b11
 };

 enum {
     MP_off= 0b00,
     MP_lsb1 = 0b01,
     MP_lsb2 = 0b10,
     MP_lsb3 = 0b11
 };
  enum {
     MP_analog_0_100= 0b00,
     MP_analog_10_90 = 0b01,
     MP_pwm = 0b10
     //MP_lsb3 = 0b11
 };
  enum {
     MP_hz_115= 0b00,
     MP_hz_230 = 0b01,
     MP_hz_460= 0b10,
     MP_hz_920 = 0b11
 };

// enum {
//     MP_CONT_YGNV    = 0b00, // yellow, green, blue, violet - continuous
//     MP_CONT_ROYG    = 0b01, // red, orange, yellow, green - continuous
//     MP_CONT_ROYGBR  = 0b10, // red, orange, yellow, green, violet - continuous
//     MP_ONESHOT      = 0b11  // everything - one-shot
// };

/***** Extern of Class Definition *****/
extern const mp_obj_type_t breakout_as5600_BreakoutAS5600_type;

/***** Extern of Class Methods *****/
 extern mp_obj_t BreakoutAS5600_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *all_args);
// extern mp_obj_t BreakoutAS7262_reset(mp_obj_t self_in);
// extern mp_obj_t BreakoutAS7262_device_type(mp_obj_t self_in);
// extern mp_obj_t BreakoutAS7262_hardware_version(mp_obj_t self_in);
// extern mp_obj_t BreakoutAS7262_firmware_version(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_rawAngle(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_readAngle(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_getDirection(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_getZMCO(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setDirection(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_setZPosition(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getZPosition(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setMPosition(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getMPosition(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setMaxAngle(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getMaxAngle(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setMaxAngle(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_setConfigure(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getConfigure(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setPowerMode(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getPowerMode(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setHysteresis(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getHysteresis(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setOutputMode(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getOutputMode(mp_obj_t self_in);
extern mp_obj_t BreakoutAS5600_setPWMFrequency(mp_obj_t self_in, mp_obj_t value_in);
extern mp_obj_t BreakoutAS5600_getPWMFrequency(mp_obj_t self_in);