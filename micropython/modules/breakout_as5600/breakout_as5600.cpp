#include "libraries/breakout_as5600/breakout_as5600.hpp"
#include "common/pimoroni_i2c.hpp"
#include "micropython/modules/util.hpp"


using namespace pimoroni;

extern "C" {
#include "breakout_as5600.h"
#include "pimoroni_i2c.h"

/***** Variables Struct *****/
typedef struct _breakout_as5600_BreakoutAS5600_obj_t {
    mp_obj_base_t base;
    BreakoutAS5600 *breakout;
    _PimoroniI2C_obj_t *i2c;
} breakout_as5600_BreakoutAS5600_obj_t;



/***** Constructor *****/
mp_obj_t BreakoutAS5600_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *all_args) {
    breakout_as5600_BreakoutAS5600_obj_t *self = nullptr;

    enum { ARG_i2c, ARG_int };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_i2c, MP_ARG_OBJ, {.u_obj = nullptr} },
        { MP_QSTR_interrupt, MP_ARG_INT, {.u_int = PIN_UNUSED} },
    };

    // Parse args.
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    self = mp_obj_malloc(breakout_as5600_BreakoutAS5600_obj_t, &breakout_as5600_BreakoutAS5600_type);

    self->i2c = PimoroniI2C_from_machine_i2c_or_native(args[ARG_i2c].u_obj);

    self->breakout = m_new_class(BreakoutAS5600, (pimoroni::I2C *)(self->i2c->i2c), args[ARG_int].u_int);

    if(!self->breakout->init()) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("BreakoutAS5600: breakout not found when initialising"));
    }

    return MP_OBJ_FROM_PTR(self);
}

/***** Methods *****/
// mp_obj_t BreakoutAS5600_reset(mp_obj_t self_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
//     self->breakout->reset();

//     return mp_const_none;
// }

// mp_obj_t BreakoutAS5600_device_type(mp_obj_t self_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
//     return mp_obj_new_int(self->breakout->device_type());
// }

// mp_obj_t BreakoutAS5600_hardware_version(mp_obj_t self_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
//     return mp_obj_new_int(self->breakout->hardware_version());
// }

// mp_obj_t BreakoutAS5600_firmware_version(mp_obj_t self_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

//     uint8_t major, minor, sub;
//     self->breakout->firmware_version(major, minor, sub);

//     mp_obj_t tuple[3];
//     tuple[0] = mp_obj_new_int(major);
//     tuple[1] = mp_obj_new_float(minor);
//     tuple[2] = mp_obj_new_float(sub);
//     return mp_obj_new_tuple(3, tuple);
// }

// mp_obj_t BreakoutAS5600_rawAngle(mp_obj_t self_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
//     BreakoutAS5600::reading reading = self->breakout->read();
// 
//     mp_obj_t tuple[6];
//     tuple[1] = mp_obj_new_float(reading.orange);
//     tuple[2] = mp_obj_new_float(reading.yellow);
//     tuple[3] = mp_obj_new_float(reading.green);
//     tuple[4] = mp_obj_new_float(reading.blue);
//     tuple[5] = mp_obj_new_float(reading.violet);
//     return mp_obj_new_tuple(6, tuple);
// }
 mp_obj_t BreakoutAS5600_readAngle(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->readAngle());
 }
 mp_obj_t BreakoutAS5600_rawAngle(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->rawAngle());
 }
 /////////////////////////////////////
  mp_obj_t BreakoutAS5600_getDirection(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     mp_obj_t tuple[2] = {
         //mp_obj_new_str("cw", 2),
         //mp_obj_new_str("ccw", 3),
         MP_ROM_QSTR(MP_QSTR_cw),
         MP_ROM_QSTR(MP_QSTR_ccw),
     };
     return tuple[self->breakout->getDirection()];
 }
/////////////////////////////
  mp_obj_t BreakoutAS5600_setDirection(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     //int value = mp_obj_get_int(value_in) & 1;
     int value = mp_obj_get_int(value_in) ;
    
     self->breakout->setDirection((BreakoutAS5600::Direction)value);

     return mp_const_none;
 }

   mp_obj_t BreakoutAS5600_getZMCO(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->getZMCO());
 }

   mp_obj_t BreakoutAS5600_setZPosition(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     //int value = mp_obj_get_int(value_in) & 1;
     int value = mp_obj_get_int(value_in) ;
    
     self->breakout->setZPosition((uint16_t)value);

     return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getZPosition(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->getZPosition());
 }

    mp_obj_t BreakoutAS5600_setMPosition(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     //int value = mp_obj_get_int(value_in) & 1;
     int value = mp_obj_get_int(value_in) ;
    
     self->breakout->setMPosition((uint16_t)value);

     return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getMPosition(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->getMPosition());
 }

     mp_obj_t BreakoutAS5600_setMaxAngle(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     //int value = mp_obj_get_int(value_in) & 1;
     int value = mp_obj_get_int(value_in) ;
    
     self->breakout->setMaxAngle((uint16_t)value);

     return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getMaxAngle(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->getMaxAngle());
 }

      mp_obj_t BreakoutAS5600_setConfigure(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     //int value = mp_obj_get_int(value_in) & 1;
     int value = mp_obj_get_int(value_in) ;
    
     self->breakout->setConfigure((uint16_t)value);

     return mp_const_none;
 }
    mp_obj_t BreakoutAS5600_getConfigure(mp_obj_t self_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
    return mp_obj_new_int(self->breakout->getConfigure());
 }
//     mp_obj_t BreakoutAS5600_setConfigure(mp_obj_t self_in, mp_obj_t value_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

//      //int value = mp_obj_get_int(value_in) & 1;
//     int value = mp_obj_get_int(value_in) & 0x3 ;
    
//      self->breakout->setConfigure((uint16_t)value);

//      return mp_const_none;
//  }

    mp_obj_t BreakoutAS5600_getPowerMode(mp_obj_t self_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
    return mp_obj_new_int(self->breakout->getPowerMode());
 }
    mp_obj_t BreakoutAS5600_setPowerMode(mp_obj_t self_in, mp_obj_t value_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

     int value = mp_obj_get_int(value_in) & 3 ;
    
     self->breakout->setPowerMode((BreakoutAS5600::PowerMode)value);
     //self->breakout->setPowerMode(static_cast<pimoroni::BreakoutAS5600::PowerMode>(value));

     return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getHysteresis(mp_obj_t self_in) {
     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
     return mp_obj_new_int(self->breakout->getHysteresis());
 }
    mp_obj_t BreakoutAS5600_setHysteresis(mp_obj_t self_in, mp_obj_t value_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

    int value = mp_obj_get_int(value_in) & 3 ;
    
    self->breakout->setHysteresis((BreakoutAS5600::Hysteresis)value);

    return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getOutputMode(mp_obj_t self_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
    return mp_obj_new_int(self->breakout->getOutputMode());
 }
    mp_obj_t BreakoutAS5600_setOutputMode(mp_obj_t self_in, mp_obj_t value_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

    int value = mp_obj_get_int(value_in) & 3;

    self->breakout->setOutputMode((BreakoutAS5600::OutputMode)value);

    return mp_const_none;
 }

    mp_obj_t BreakoutAS5600_getPWMFrequency(mp_obj_t self_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);
    return mp_obj_new_int(self->breakout->getPWMFrequency());
 }
    mp_obj_t BreakoutAS5600_setPWMFrequency(mp_obj_t self_in, mp_obj_t value_in) {
    breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

    int value = mp_obj_get_int(value_in) & 3;

    self->breakout->setPWMFrequency((BreakoutAS5600::PWMFrequency)value);

    return mp_const_none;
 }
// mp_obj_t BreakoutAS5600_set_illumination_current(mp_obj_t self_in, mp_obj_t value_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

//     int value = mp_obj_get_int(value_in) & 3;

//     self->breakout->set_illumination_current((BreakoutAS5600::illumination_current)value);

//     return mp_const_none;
// }

// mp_obj_t BreakoutAS5600_set_integration_time(mp_obj_t self_in, mp_obj_t value_in) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

//     self->breakout->set_integration_time(mp_obj_get_float(value_in));

//     return mp_const_none;
// }

// mp_obj_t BreakoutAS5600_set_leds(mp_obj_t self_in, mp_obj_t illumination, mp_obj_t indicator) {
//     breakout_as5600_BreakoutAS5600_obj_t *self = MP_OBJ_TO_PTR2(self_in, breakout_as5600_BreakoutAS5600_obj_t);

//     self->breakout->set_leds(
//         illumination == mp_const_true,
//         indicator == mp_const_true
//     );

//     return mp_const_none;
// }
}