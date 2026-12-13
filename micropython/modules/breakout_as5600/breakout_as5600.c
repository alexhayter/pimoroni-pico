#include "breakout_as5600.h"

////////////////////////////////////////////////////////////////////////////////////////////////////
// BreakoutAS7262 Class
////////////////////////////////////////////////////////////////////////////////////////////////////

// /***** Methods *****/
// MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS7262_reset_obj, BreakoutAS7262_reset);
// MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS7262_device_type_obj, BreakoutAS7262_device_type);
// MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS7262_hardware_version_obj, BreakoutAS7262_hardware_version);
// MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS7262_firmware_version_obj, BreakoutAS7262_firmware_version);
 MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_readAngle_obj, BreakoutAS5600_readAngle);
 MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_rawAngle_obj, BreakoutAS5600_rawAngle);
 
 MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getDirection_obj, BreakoutAS5600_getDirection);
 MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setDirection_obj, BreakoutAS5600_setDirection);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getZMCO_obj, BreakoutAS5600_getZMCO);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getZPosition_obj, BreakoutAS5600_getZPosition);
MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setZPosition_obj, BreakoutAS5600_setZPosition);
MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setMPosition_obj, BreakoutAS5600_setMPosition);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getMPosition_obj, BreakoutAS5600_getMPosition);
MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setMaxAngle_obj, BreakoutAS5600_setMaxAngle);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getMaxAngle_obj, BreakoutAS5600_getMaxAngle);
MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setConfigure_obj, BreakoutAS5600_setConfigure);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getConfigure_obj, BreakoutAS5600_getConfigure);

MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setPowerMode_obj, BreakoutAS5600_setPowerMode);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getPowerMode_obj, BreakoutAS5600_getPowerMode);

MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setHysteresis_obj, BreakoutAS5600_setHysteresis);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getHysteresis_obj, BreakoutAS5600_getHysteresis);

MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setOutputMode_obj, BreakoutAS5600_setOutputMode);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getOutputMode_obj, BreakoutAS5600_getOutputMode);

MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS5600_setPWMFrequency_obj, BreakoutAS5600_setPWMFrequency);
MP_DEFINE_CONST_FUN_OBJ_1(BreakoutAS5600_getPWMFrequency_obj, BreakoutAS5600_getPWMFrequency);
// MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS7262_set_measurement_mode_obj, BreakoutAS7262_set_measurement_mode);
// MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS7262_set_indicator_current_obj, BreakoutAS7262_set_indicator_current);
// MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS7262_set_illumination_current_obj, BreakoutAS7262_set_illumination_current);
// MP_DEFINE_CONST_FUN_OBJ_2(BreakoutAS7262_set_integration_time_obj, BreakoutAS7262_set_integration_time);
// MP_DEFINE_CONST_FUN_OBJ_3(BreakoutAS7262_set_leds_obj, BreakoutAS7262_set_leds);

/***** Binding of Methods *****/
static const mp_rom_map_elem_t BreakoutAS5600_locals_dict_table[] = {
    // { MP_ROM_QSTR(MP_QSTR_reset), MP_ROM_PTR(&BreakoutAS7262_reset_obj) },
    // { MP_ROM_QSTR(MP_QSTR_device_type), MP_ROM_PTR(&BreakoutAS7262_device_type_obj) },
    // { MP_ROM_QSTR(MP_QSTR_hardware_version), MP_ROM_PTR(&BreakoutAS7262_hardware_version_obj) },
    // { MP_ROM_QSTR(MP_QSTR_firmware_version), MP_ROM_PTR(&BreakoutAS7262_firmware_version_obj) },
    { MP_ROM_QSTR(MP_QSTR_rawAngle), MP_ROM_PTR(&BreakoutAS5600_rawAngle_obj) },
    { MP_ROM_QSTR(MP_QSTR_readAngle), MP_ROM_PTR(&BreakoutAS5600_readAngle_obj) },
    { MP_ROM_QSTR(MP_QSTR_getDirection), MP_ROM_PTR(&BreakoutAS5600_getDirection_obj) },
    { MP_ROM_QSTR(MP_QSTR_getZMCO), MP_ROM_PTR(&BreakoutAS5600_getZMCO_obj) },
    { MP_ROM_QSTR(MP_QSTR_setDirection), MP_ROM_PTR(&BreakoutAS5600_setDirection_obj) },
    { MP_ROM_QSTR(MP_QSTR_setZPosition), MP_ROM_PTR(&BreakoutAS5600_setZPosition_obj) },
    { MP_ROM_QSTR(MP_QSTR_getZPosition), MP_ROM_PTR(&BreakoutAS5600_getZPosition_obj) },
    { MP_ROM_QSTR(MP_QSTR_setMPosition), MP_ROM_PTR(&BreakoutAS5600_setMPosition_obj) },
    { MP_ROM_QSTR(MP_QSTR_getMPosition), MP_ROM_PTR(&BreakoutAS5600_getMPosition_obj) },
    { MP_ROM_QSTR(MP_QSTR_setMaxAngle), MP_ROM_PTR(&BreakoutAS5600_setMaxAngle_obj) },
    { MP_ROM_QSTR(MP_QSTR_getMaxAngle), MP_ROM_PTR(&BreakoutAS5600_getMaxAngle_obj) },
    { MP_ROM_QSTR(MP_QSTR_setConfigure), MP_ROM_PTR(&BreakoutAS5600_setConfigure_obj) },
    { MP_ROM_QSTR(MP_QSTR_getConfigure), MP_ROM_PTR(&BreakoutAS5600_getConfigure_obj) },
    { MP_ROM_QSTR(MP_QSTR_setPowerMode), MP_ROM_PTR(&BreakoutAS5600_setPowerMode_obj) },
    { MP_ROM_QSTR(MP_QSTR_getPowerMode), MP_ROM_PTR(&BreakoutAS5600_getPowerMode_obj) },
    { MP_ROM_QSTR(MP_QSTR_setHysteresis), MP_ROM_PTR(&BreakoutAS5600_setHysteresis_obj) },
    { MP_ROM_QSTR(MP_QSTR_getHysteresis), MP_ROM_PTR(&BreakoutAS5600_getHysteresis_obj) },
    { MP_ROM_QSTR(MP_QSTR_setOutputMode), MP_ROM_PTR(&BreakoutAS5600_setOutputMode_obj) },
    { MP_ROM_QSTR(MP_QSTR_getOutputMode), MP_ROM_PTR(&BreakoutAS5600_getOutputMode_obj) },
    { MP_ROM_QSTR(MP_QSTR_setPWMFrequency), MP_ROM_PTR(&BreakoutAS5600_setPWMFrequency_obj) },
    { MP_ROM_QSTR(MP_QSTR_getPWMFrequency), MP_ROM_PTR(&BreakoutAS5600_getPWMFrequency_obj) },
    // { MP_ROM_QSTR(MP_QSTR_set_measurement_mode), MP_ROM_PTR(&BreakoutAS7262_set_measurement_mode_obj) },
    // { MP_ROM_QSTR(MP_QSTR_set_indicator_current), MP_ROM_PTR(&BreakoutAS7262_set_indicator_current_obj) },
    // { MP_ROM_QSTR(MP_QSTR_set_illumination_current), MP_ROM_PTR(&BreakoutAS7262_set_illumination_current_obj) },
    // { MP_ROM_QSTR(MP_QSTR_set_integration_time), MP_ROM_PTR(&BreakoutAS7262_set_integration_time_obj) },
    // { MP_ROM_QSTR(MP_QSTR_set_leds), MP_ROM_PTR(&BreakoutAS7262_set_leds_obj) },

    { MP_ROM_QSTR(MP_QSTR_cw), MP_ROM_INT(MP_cw) },
    { MP_ROM_QSTR(MP_QSTR_ccw), MP_ROM_INT(MP_ccw) },

    { MP_ROM_QSTR(MP_QSTR_normal), MP_ROM_INT(MP_normal) },
    { MP_ROM_QSTR(MP_QSTR_low1), MP_ROM_INT(MP_low1) },
    { MP_ROM_QSTR(MP_QSTR_low2), MP_ROM_INT(MP_low2) },
    { MP_ROM_QSTR(MP_QSTR_low3), MP_ROM_INT(MP_low3) },

    { MP_ROM_QSTR(MP_QSTR_off), MP_ROM_INT(MP_off) },
    { MP_ROM_QSTR(MP_QSTR_lsb1), MP_ROM_INT(MP_lsb1) },
    { MP_ROM_QSTR(MP_QSTR_lsb2), MP_ROM_INT(MP_lsb2) },
    { MP_ROM_QSTR(MP_QSTR_lsb3), MP_ROM_INT(MP_lsb3) },

    { MP_ROM_QSTR(MP_QSTR_analog_0_100), MP_ROM_INT(MP_analog_0_100) },
    { MP_ROM_QSTR(MP_QSTR_analog_10_90), MP_ROM_INT(MP_analog_10_90) },
    { MP_ROM_QSTR(MP_QSTR_pwm), MP_ROM_INT(MP_pwm) },

    { MP_ROM_QSTR(MP_QSTR_hz_115), MP_ROM_INT(MP_hz_115) },
    { MP_ROM_QSTR(MP_QSTR_hz_230), MP_ROM_INT(MP_hz_230) },
    { MP_ROM_QSTR(MP_QSTR_hz_460), MP_ROM_INT(MP_hz_460) },
    { MP_ROM_QSTR(MP_QSTR_hz_920), MP_ROM_INT(MP_hz_920) },
};
static MP_DEFINE_CONST_DICT(BreakoutAS5600_locals_dict, BreakoutAS5600_locals_dict_table);

/***** Class Definition *****/
#ifdef MP_DEFINE_CONST_OBJ_TYPE
MP_DEFINE_CONST_OBJ_TYPE(
    breakout_as5600_BreakoutAS5600_type,
    MP_QSTR_BreakoutAS5600,
    MP_TYPE_FLAG_NONE,
    make_new, BreakoutAS5600_make_new,
    //make_new, BreakoutAS5600_rawAngle,
    locals_dict, (mp_obj_dict_t*)&BreakoutAS5600_locals_dict
);
#else
const mp_obj_type_t breakout_as5600_BreakoutAS5600_type = {
    { &mp_type_type },
    .name = MP_QSTR_BreakoutAS5600,
    .make_new = BreakoutAS5600_make_new,
    .locals_dict = (mp_obj_dict_t*)&BreakoutAS5600
    _locals_dict,
};
#endif


////////////////////////////////////////////////////////////////////////////////////////////////////
// breakout_as5600 Module
////////////////////////////////////////////////////////////////////////////////////////////////////

/***** Globals Table *****/
static const mp_map_elem_t breakout_as5600_globals_table[] = {
    { MP_OBJ_NEW_QSTR(MP_QSTR___name__), MP_OBJ_NEW_QSTR(MP_QSTR_breakout_as5600) },
    { MP_OBJ_NEW_QSTR(MP_QSTR_BreakoutAS5600), (mp_obj_t)&breakout_as5600_BreakoutAS5600_type },
};
static MP_DEFINE_CONST_DICT(mp_module_breakout_as5600_globals, breakout_as5600_globals_table);

/***** Module Definition *****/
const mp_obj_module_t breakout_as5600_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t*)&mp_module_breakout_as5600_globals,
};

////////////////////////////////////////////////////////////////////////////////////////////////////
#if MICROPY_VERSION <= 70144
MP_REGISTER_MODULE(MP_QSTR_breakout_as5600, breakout_as5600_user_cmodule, MODULE_BREAKOUT_AS5600_ENABLED);
#else
MP_REGISTER_MODULE(MP_QSTR_breakout_as5600, breakout_as5600_user_cmodule);
#endif
////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////