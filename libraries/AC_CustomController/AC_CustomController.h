
/*
 * AC_CustomController.h
 *
 *  Created on: 29 oct 2025
 *      Author: ROL
 */

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_Logger/AP_Logger.h>

class AC_CustomController {
public:
    AC_CustomController();

    // Inicializacion
    void init();
    void reset_I_terms();

    // Controladores en cascada (del mas rapido al mas lento)
    void rate_controller_run(const Vector3f &gyro_latest);
    void attitude_controller_run();//inner loop
    void velocity_controller_run();
    void position_controller_run(); //outer loop

    // Setters para referencias externas
    void set_position_target(const Vector3f &pos_target);
    void set_velocity_target(const Vector3f &vel_target);
    void set_attitude_target(float roll, float pitch, float yaw);
    void set_yaw_target(float yaw);  // NUEVO: solo actualiza yaw sin tocar roll/pitch
    void set_rate_target(const Vector3f &rate_target);
    void set_throttle(float throttle);
    void set_flagYaw(bool opt){ flag_yaw=opt;}
    void set_throttle_hover(float thr) { _throttle_hover = thr; }
    void reset_z_pids() {
         _vel_pid_z.integrator = 0.0f;
         _pos_pid_z.integrator = 0.0f;
         _vel_pid_z.last_error = 0.0f;
         _pos_pid_z.last_error = 0.0f;
     }
    void reset_time_updates() {
            uint32_t now = AP_HAL::millis();
            _last_position_update_ms = now;
            _last_velocity_update_ms = now;
            // Opcional: Resetear last_errors para evitar spikes por derivada
            _vel_pid_x.last_error = 0.0f;
            _vel_pid_y.last_error = 0.0f;
            _vel_pid_z.last_error = 0.0f;
        }

    // Bumpless transfer: Inicializa cascada PID sin transientes
    void init_position_mode_smooth();

    // Getters
    void get_motor_outputs(float outputs[4]);
    bool get_flagYaw(){
        return flag_yaw;
    }

    Vector3f get_position_error() const { return _position_error; }
    Vector3f get_velocity_error() const { return _velocity_error; }
    Vector3f get_position_target() const;
    Vector3f get_rate_target() const;

    // Modos de control
    enum ControlMode {
        RATE_MODE, //0
        ATTITUDE_MODE, //1
        VELOCITY_MODE,//2
        POSITION_MODE //3
    };

    void set_control_mode(ControlMode mode) { _control_mode = mode; }
    ControlMode get_control_mode() const { return _control_mode; }

    // Parametros configurables
    static const struct AP_Param::GroupInfo var_info[];
  // Logging
    void log_controller_state();
private:
    // ========== ESTRUCTURAS DE CONTROL ==========

    // PID para rate control
    struct RatePID {
        float kp;
        float ki;
        float kd;
        float integrator;
        float last_error;
        float output_max;
        float output_min;
        float imax;  // Anti-windup limit
        float derivative_filtered;  // Derivative con filtro aplicado
        float last_derivative;      // Para el filtro
    };

    RatePID _rate_pid_roll;
    RatePID _rate_pid_pitch;
    RatePID _rate_pid_yaw;

    // P controller para attitude (convierte attitude error a rate target)
    struct AttitudeP {
        float kp;
        float max_rate_output;  // Limite de salida en rad/s
    };

    AttitudeP _att_p_roll;
    AttitudeP _att_p_pitch;
    AttitudeP _att_p_yaw;

    // PID para velocity control (convierte velocity a attitude target)
    struct VelocityPID {
        float kp;
        float ki;
        float kd;
        float integrator;
        float last_error;
        float imax;
        float output_max;  // Limite en radianes para attitude target
        float derivative_filtered;  // Derivative con filtro aplicado
        float last_derivative;      // Para el filtro
    };

    VelocityPID _vel_pid_x;
    VelocityPID _vel_pid_y;
    VelocityPID _vel_pid_z;

    // PID para position control (convierte position a velocity target)
    struct PositionPID {
        float kp;
        float ki;
        float kd;
        float integrator;
        float last_error;
        float imax;
        float output_max;  // Limite en m/s para velocity target
    };

    PositionPID _pos_pid_x;
    PositionPID _pos_pid_y;
    PositionPID _pos_pid_z;

    // ========== TARGETS Y ESTADOS ==========

    // Targets de cada nivel
    Vector3f _position_target;   // m (NED frame)
    Vector3f _velocity_target;   // m/s (NED frame)
    Vector3f _attitude_target;   // rad (roll, pitch, yaw)
    Vector3f _rate_target;       // rad/s (body frame)
    Vector3f _rate_target2;       // rad/s (body frame)

    // Estados actuales
    Vector3f _position_current;  // m
    Vector3f _velocity_current;  // m/s
    Vector3f _attitude_current;  // rad
    Vector3f _rate_current;      // rad/s

    // Errores
    Vector3f _position_error;
    Vector3f _velocity_error;
    Vector3f _attitude_error;
    Vector3f _rate_error;

    // Motor outputs y throttle
    float _motor_outputs[4];
    float _throttle;
    float _throttle_hover;  // Throttle estimado para hover
    //flags
    bool flag_yaw;
    bool _just_transitioned_to_position;  // Skip position_controller primer ciclo
    // Modo de control actual
    ControlMode _control_mode;

    // ========== FUNCIONES AUXILIARES ==========

    // Ejecutar PIDs
    float run_pid(RatePID &pid, float error, float dt);
    float run_velocity_pid(VelocityPID &pid, float error, float dt);
    float run_position_pid(PositionPID &pid, float error, float dt);

    // Funciones de saturacion y limites
    void constrain_velocity_target(Vector3f &vel);
    void constrain_attitude_target(Vector3f &att);
    void constrain_rate_target(Vector3f &rate);

    // Mixer
    void mixer_quad_x(float roll, float pitch, float yaw,
                      float throttle, float outputs[4]);

    // Conversion de frames
    void body_to_ned_velocity(const Vector3f &body_vel,
                              Vector3f &ned_vel,
                              float yaw);
    void ned_to_body_velocity(const Vector3f &ned_vel,
                              Vector3f &body_vel,
                              float yaw);

    // Actualizar estados desde sensores
    void update_position_and_velocity();
    void update_attitude_and_rates(const Vector3f &gyro_latest);

    // ========== PARÁMETROS AP_Param ==========

    // Rate controller params
    AP_Float _rate_roll_p, _rate_roll_i, _rate_roll_d, _rate_roll_imax;
    AP_Float _rate_pitch_p, _rate_pitch_i, _rate_pitch_d, _rate_pitch_imax;
    AP_Float _rate_yaw_p, _rate_yaw_i, _rate_yaw_d, _rate_yaw_imax;

    // Attitude controller params
    AP_Float _att_roll_p, _att_pitch_p, _att_yaw_p;
    AP_Float _att_max_rate;

    // Velocity controller params
    AP_Float _vel_xy_p, _vel_xy_i, _vel_xy_d, _vel_xy_imax;
    AP_Float _vel_z_p, _vel_z_i, _vel_z_d, _vel_z_imax;
    AP_Float _vel_max_xy, _vel_max_z_up, _vel_max_z_down;

    // Position controller params
    //AP_Float _pos_xy_p, _pos_xy_i, _pos_xy_d, _pos_xy_imax;
    AP_Float _pos_xy_p;
    //AP_Float _pos_z_p, _pos_z_i, _pos_z_d, _pos_z_imax;
    AP_Float _pos_z_p;
    AP_Float _pos_max_vel_xy, _pos_max_vel_z;

    // Throttle hover estimate
    AP_Float _throttle_hover_est;

    // Timing
    uint32_t _last_position_update_ms;
    uint32_t _last_velocity_update_ms;
    uint32_t _last_log_update_ms;
};
