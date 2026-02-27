/* AC_CustomController.cpp
 *
 *  Created on: 29 oct 2025
 *      Author: ogarc
 */
#include "AC_CustomController.h"

// Tabla de parametros
const AP_Param::GroupInfo AC_CustomController::var_info[] = {
    // Rate controller
    AP_GROUPINFO("RATE_RLL_P", 1, AC_CustomController, _rate_roll_p, 0.13f), // bien
    AP_GROUPINFO("RATE_RLL_I", 2, AC_CustomController, _rate_roll_i, 0.100f),//bien
    AP_GROUPINFO("RATE_RLL_D", 3, AC_CustomController,  _rate_roll_d, 0.003f),//0.003//bien
    AP_GROUPINFO("RATE_RLL_IMAX", 4, AC_CustomController, _rate_roll_imax, 0.5f),//bien
    AP_GROUPINFO("RATE_PIT_P", 5, AC_CustomController,_rate_pitch_p, 0.13f), //bien
    AP_GROUPINFO("RATE_PIT_I", 6, AC_CustomController, _rate_pitch_i, 0.100f),//bien
    AP_GROUPINFO("RATE_PIT_D", 7, AC_CustomController, _rate_pitch_d, 0.003f),//0.003 //bien
    AP_GROUPINFO("RATE_PIT_IMAX", 8, AC_CustomController, _rate_pitch_imax, 0.5f),//bien
    AP_GROUPINFO("RATE_YAW_P", 9, AC_CustomController, _rate_yaw_p, 0.180f), //bien
    AP_GROUPINFO("RATE_YAW_I", 10, AC_CustomController, _rate_yaw_i, 0.015f),//bien
    AP_GROUPINFO("RATE_YAW_D", 11, AC_CustomController, _rate_yaw_d, 0.000f),//bien
    AP_GROUPINFO("RATE_YAW_IMAX", 12, AC_CustomController, _rate_yaw_imax, 0.4f),//bien

    // Attitude controller
    AP_GROUPINFO("ATT_RLL_P", 13, AC_CustomController, _att_roll_p, 3.8f), //4.4
    AP_GROUPINFO("ATT_PIT_P", 14, AC_CustomController, _att_pitch_p, 3.8f),//4.4
    AP_GROUPINFO("ATT_YAW_P", 15, AC_CustomController, _att_yaw_p, 2.0f),
    AP_GROUPINFO("ATT_MAX_RATE", 16, AC_CustomController,_att_max_rate, 1.5f), // aprox 180 deg/s

    // Velocity controller
    AP_GROUPINFO("VEL_XY_P", 17, AC_CustomController, _vel_xy_p, 0.9f),//1.0 // ajustando
    AP_GROUPINFO("VEL_XY_I", 18, AC_CustomController, _vel_xy_i, 0.35f),//0.5// ajustando
    AP_GROUPINFO("VEL_XY_D", 19, AC_CustomController, _vel_xy_d, 0.0f),//0.1
    AP_GROUPINFO("VEL_XY_IMAX", 20, AC_CustomController, _vel_xy_imax, 2.0f),
    AP_GROUPINFO("VEL_Z_P", 21, AC_CustomController, _vel_z_p, 0.8f),
    AP_GROUPINFO("VEL_Z_I", 22, AC_CustomController, _vel_z_i, 0.35f),
    AP_GROUPINFO("VEL_Z_D", 23, AC_CustomController, _vel_z_d, 0.0f),
    AP_GROUPINFO("VEL_Z_IMAX", 24, AC_CustomController, _vel_z_imax, 5.0f),

    AP_GROUPINFO("VEL_MAX_XY", 25, AC_CustomController, _vel_max_xy, 4.0f),      // 5 m/s valores originales
    AP_GROUPINFO("VEL_MAX_Z_UP", 26, AC_CustomController, _vel_max_z_up, 1.4f),    // 2.5 m/s
    AP_GROUPINFO("VEL_MAX_Z_DN", 27, AC_CustomController, _vel_max_z_down, 0.8f),  // 1.5 m/s

    // Position controller
    AP_GROUPINFO("POS_XY_P", 28, AC_CustomController, _pos_xy_p, 1.0f),
    //AP_GROUPINFO("POS_XY_I", 29, AC_CustomController,_pos_xy_i, 0.0f),
    //AP_GROUPINFO("POS_XY_D", 30, AC_CustomController, _pos_xy_d, 0.0f),
    //AP_GROUPINFO("POS_XY_IMAX", 31, AC_CustomController, _pos_xy_imax, 0.0f),

    AP_GROUPINFO("POS_Z_P", 29, AC_CustomController, _pos_z_p, 0.8f),
    //AP_GROUPINFO("POS_Z_I", 33, AC_CustomController, _pos_z_i, 0.0f),
    //AP_GROUPINFO("POS_Z_D", 34, AC_CustomController, _pos_z_d, 0.0f),
    //AP_GROUPINFO("POS_Z_IMAX", 35, AC_CustomController, _pos_z_imax, 0.0f),

    AP_GROUPINFO("POS_MAX_VEL_XY", 30, AC_CustomController, _pos_max_vel_xy, 3.0f),  // 3 m/s
    AP_GROUPINFO("POS_MAX_VEL_Z", 31, AC_CustomController, _pos_max_vel_z, 1.5f),   // 2 m/s

    // Throttle hover
    AP_GROUPINFO("THR_HOVER", 32, AC_CustomController, _throttle_hover_est, 0.5f),

    AP_GROUPEND
};

AC_CustomController::AC_CustomController()
{
    AP_Param::setup_object_defaults(this, var_info);

    // Inicializar estructuras de control
    init();
}

void AC_CustomController::init()
{
    // ===== INICIALIZAR RATE PIDs =====

    // Roll
    _rate_pid_roll.kp = _rate_roll_p;
    _rate_pid_roll.ki = _rate_roll_i;
    _rate_pid_roll.kd = _rate_roll_d;
    _rate_pid_roll.imax = _rate_roll_imax;
    _rate_pid_roll.output_min = -1.0f;
    _rate_pid_roll.output_max = 1.0f;
    _rate_pid_roll.integrator = 0.0f;
    _rate_pid_roll.last_error = 0.0f;
    // Filtro
    _rate_pid_roll.derivative_filtered = 0.0f;
    _rate_pid_roll.last_derivative = 0.0f;

    // Pitch
    _rate_pid_pitch.kp = _rate_pitch_p;
    _rate_pid_pitch.ki = _rate_pitch_i;
    _rate_pid_pitch.kd = _rate_pitch_d;
    _rate_pid_pitch.imax = _rate_pitch_imax;
    _rate_pid_pitch.output_min = -1.0f;
    _rate_pid_pitch.output_max = 1.0f;
    _rate_pid_pitch.integrator = 0.0f;
    _rate_pid_pitch.last_error = 0.0f;
    _rate_pid_pitch.derivative_filtered = 0.0f;
    _rate_pid_pitch.last_derivative = 0.0f;

    // Yaw
    _rate_pid_yaw.kp = _rate_yaw_p;
    _rate_pid_yaw.ki = _rate_yaw_i;
    _rate_pid_yaw.kd = _rate_yaw_d;
    _rate_pid_yaw.imax = _rate_yaw_imax;
    _rate_pid_yaw.output_min = -1.0f;
    _rate_pid_yaw.output_max = 1.0f;
    _rate_pid_yaw.integrator = 0.0f;
    _rate_pid_yaw.last_error = 0.0f;

    // ===== INICIALIZAR ATTITUDE P CONTROLLERS =====

    _att_p_roll.kp = _att_roll_p;
    _att_p_roll.max_rate_output = _att_max_rate;

    _att_p_pitch.kp = _att_pitch_p;
    _att_p_pitch.max_rate_output = _att_max_rate;

    _att_p_yaw.kp = _att_yaw_p;
    _att_p_yaw.max_rate_output = _att_max_rate;

    // ===== INICIALIZAR VELOCITY PIDs =====

    // X (North)
    _vel_pid_x.kp = _vel_xy_p;
    _vel_pid_x.ki = _vel_xy_i;
    _vel_pid_x.kd = _vel_xy_d;
    _vel_pid_x.imax = _vel_xy_imax;
    _vel_pid_x.output_max = 10.0f;  // Max accel m/s²
    _vel_pid_x.integrator = 0.0f;
    _vel_pid_x.last_error = 0.0f;
    _vel_pid_x.derivative_filtered = 0.0f;
    _vel_pid_x.last_derivative = 0.0f;

    // Y (East)
    _vel_pid_y.kp = _vel_xy_p;
    _vel_pid_y.ki = _vel_xy_i;
    _vel_pid_y.kd = _vel_xy_d;
    _vel_pid_y.imax = _vel_xy_imax;
    _vel_pid_y.output_max = 10.0f;
    _vel_pid_y.integrator = 0.0f;
    _vel_pid_y.last_error = 0.0f;
    _vel_pid_y.derivative_filtered = 0.0f;
    _vel_pid_y.last_derivative = 0.0f;


    // Z (Down)
    _vel_pid_z.kp = _vel_z_p;
    _vel_pid_z.ki = _vel_z_i;
    _vel_pid_z.kd = _vel_z_d;
    _vel_pid_z.imax = _vel_z_imax;
    _vel_pid_z.output_max = 0.5f;
    _vel_pid_z.integrator = 0.0f;
    _vel_pid_z.last_error = 0.0f;
    _vel_pid_z.derivative_filtered = 0.0f;
    _vel_pid_z.last_derivative = 0.0f;

    // ===== INICIALIZAR POSITION PIDs =====

    // X (North)
    _pos_pid_x.kp = _pos_xy_p;
    _pos_pid_x.ki = 0.0f;//_pos_xy_i;
    _pos_pid_x.kd = 0.0f;//_pos_xy_d;
    _pos_pid_x.imax = 0.0f;//_pos_xy_imax;
    _pos_pid_x.output_max = _pos_max_vel_xy;
    _pos_pid_x.integrator = 0.0f;
    _pos_pid_x.last_error = 0.0f;

    // Y (East)
    _pos_pid_y.kp = _pos_xy_p;
    _pos_pid_y.ki =0.0f;// _pos_xy_i;
    _pos_pid_y.kd =0.0f;// _pos_xy_d;
    _pos_pid_y.imax =0.0f;// _pos_xy_imax;
    _pos_pid_y.output_max = _pos_max_vel_xy;
    _pos_pid_y.integrator = 0.0f;
    _pos_pid_y.last_error = 0.0f;

    // Z (Down)
    _pos_pid_z.kp = _pos_z_p;
    _pos_pid_z.ki = 0.0f;//_pos_z_i;
    _pos_pid_z.kd = 0.0f;//_pos_z_d;
    _pos_pid_z.imax = 0.0f;//_pos_z_imax;
    _pos_pid_z.output_max = _pos_max_vel_z;
    _pos_pid_z.integrator = 0.0f;
    _pos_pid_z.last_error = 0.0f;

    // Reset integradores
    reset_I_terms();

    // Modo inicial
    _control_mode =RATE_MODE;

    // Throttle hover
    _throttle_hover = _throttle_hover_est;
    _throttle = 0.0f;
    //iniciar flag
    flag_yaw=true;
    _just_transitioned_to_position = false;  // Inicializar flag
    // Inicializar motor outputs
    for (int i = 0; i < 4; i++) {
        _motor_outputs[i] = 0.0f;
    }

    // Timing
    _last_position_update_ms = AP_HAL::millis();
    _last_velocity_update_ms = AP_HAL::millis();
    _last_log_update_ms = AP_HAL::millis();
}

void AC_CustomController::reset_I_terms()
{
    _rate_pid_roll.integrator = 0.0f;
    _rate_pid_pitch.integrator = 0.0f;
    _rate_pid_yaw.integrator = 0.0f;

    _vel_pid_x.integrator = 0.0f;
    _vel_pid_y.integrator = 0.0f;
    _vel_pid_z.integrator = 0.0f;

    _pos_pid_x.integrator = 0.0f;
    _pos_pid_y.integrator = 0.0f;
    _pos_pid_z.integrator = 0.0f;
}

// ========== BUMPLESS TRANSFER ==========
// Esta función inicializa toda la cascada PID para evitar transientes
// al cambiar a POSITION_MODE desde un modo manual
void AC_CustomController::init_position_mode_smooth()
{
    const AP_AHRS &ahrs = AP::ahrs();

    // 1. ACTUALIZAR ESTADOS ACTUALES (crítico para tener datos frescos)
    update_position_and_velocity();

    // 2. CAPTURAR POSICIÓN ACTUAL COMO TARGET (evita error de posición)
    Location current_loc;
    if (ahrs.get_position(current_loc)) {
        const Location &home = ahrs.get_home();
        Vector2f pos_ne = home.get_distance_NE(current_loc);
        float current_pos_z_ned = -(current_loc.alt - home.alt) * 0.01f;

        _position_target.x = pos_ne.x;
        _position_target.y = pos_ne.y;
        _position_target.z = current_pos_z_ned;
    }

    // 3. INICIALIZAR TARGET DE VELOCIDAD = VELOCIDAD ACTUAL
    // Esto es CRÍTICO: evita el spike inicial en velocity error
    Vector3f current_vel;
    if (ahrs.get_velocity_NED(current_vel)) {
        _velocity_target = current_vel;
    } else {
        _velocity_target.zero();
    }

    // 4. BACK-CALCULATE ATTITUDE TARGET desde actitud actual
    // Esto evita que el velocity_controller genere un attitude target violento
    _attitude_target.x = ahrs.roll;
    _attitude_target.y = ahrs.pitch;
    _attitude_target.z = ahrs.yaw;

    // 5. BACK-CALCULATE RATE TARGET desde rate actual
    _rate_target = _rate_current;

    // 6. RESETEAR TODOS LOS INTEGRADORES (evita wind-up de estados antiguos)
    _pos_pid_x.integrator = 0.0f;
    _pos_pid_y.integrator = 0.0f;
    _pos_pid_z.integrator = 0.0f;

    _vel_pid_x.integrator = 0.0f;
    _vel_pid_y.integrator = 0.0f;
    _vel_pid_z.integrator = 0.0f;

    // 7. INICIALIZAR LAST_ERROR de todos los PIDs (evita spike en derivada)
    _pos_pid_x.last_error = 0.0f;
    _pos_pid_y.last_error = 0.0f;
    _pos_pid_z.last_error = 0.0f;

    _vel_pid_x.last_error = 0.0f;
    _vel_pid_y.last_error = 0.0f;
    _vel_pid_z.last_error = 0.0f;

    // Resetear también derivative_filtered (evita transiente en filtro)
    _vel_pid_x.derivative_filtered = 0.0f;
    _vel_pid_y.derivative_filtered = 0.0f;
    _vel_pid_z.derivative_filtered = 0.0f;

    // 8. RESETEAR TIMING (evita cálculo de dt gigante)
    uint32_t now = AP_HAL::millis();
    _last_position_update_ms = now;
    _last_velocity_update_ms = now;

    // 9. CALCULAR ERRORES INICIALES (deben ser ~cero después de todo lo anterior)
    _position_error = _position_target - _position_current;
    _velocity_error = _velocity_target - _velocity_current;
    _attitude_error = _attitude_target - _attitude_current;
    _rate_error = _rate_target - _rate_current;

    // 10. ACTIVAR FLAG: Saltarse position_controller en PRIMER ciclo
    // Esto evita que position_controller sobrescriba el velocity_target que acabamos de capturar
    _just_transitioned_to_position = true;
}
// ========== FIN BUMPLESS TRANSFER ==========


void AC_CustomController::rate_controller_run(const Vector3f &gyro_latest)
{
    // Actualizar estado actual
    update_attitude_and_rates(gyro_latest);

    // Calcular errores
    _rate_error = _rate_target - _rate_current;

    // dt fijo para 400 Hz
    const float dt = 0.0025f;

    // Ejecutar PIDs para cada eje
    float roll_output = run_pid(_rate_pid_roll, _rate_error.x, dt);
    float pitch_output = run_pid(_rate_pid_pitch, _rate_error.y, dt);
    float yaw_output = run_pid(_rate_pid_yaw, _rate_error.z, dt);

    // Mixer
    mixer_quad_x(roll_output, pitch_output, yaw_output,
                 _throttle, _motor_outputs);
}

float AC_CustomController::run_pid(RatePID &pid, float error, float dt)
{
    // Proporcional
    float p_term = pid.kp * error;

    // Integral con anti-windup
    pid.integrator += error * dt;

    // Clamping del integrador
    pid.integrator = constrain_float(pid.integrator, -pid.imax, pid.imax);
    float i_term = pid.ki * pid.integrator;

    // Derivativo con filtrado
    //  FILTRO PASA-BAJAS
    float derivative_raw = (error - pid.last_error) / dt;
    pid.last_error = error;

        // Filtro de 25 Hz
    const float cutoff_freq = 20.0f; // Hz
    const float rc = 1.0f / (2.0f * M_PI * cutoff_freq);
    const float alpha = dt / (dt + rc);

        // Aplicar filtro exponencial
    pid.derivative_filtered = alpha * derivative_raw +(1.0f - alpha) * pid.derivative_filtered;

    float d_term = pid.kd * pid.derivative_filtered; // ← Usa el filtrado
        // FIN DEL FILTRO

    // Salida total
    float output = p_term + i_term + d_term;

    // Saturacion de salida
    output = constrain_float(output, pid.output_min, pid.output_max);

    return output;
}

void AC_CustomController::attitude_controller_run()
{
    // Solo ejecutar si estamos en modo attitude o superior
    if (_control_mode < ATTITUDE_MODE) {
        return;
    }

    // Obtener actitud actual del AHRS
    const AP_AHRS &ahrs = AP::ahrs();

    _attitude_current.x = ahrs.roll;
    _attitude_current.y = ahrs.pitch;
    _attitude_current.z = ahrs.yaw;

    // Calcular errores
    _attitude_error = _attitude_target - _attitude_current;

    // Wrap YAW error a [-pi, pi]
    _attitude_error.z = wrap_PI(_attitude_error.z);


     //Controlador P: attitude error -> rate target
    Vector3f rate_target;
    rate_target.x = _att_p_roll.kp * _attitude_error.x;
    rate_target.y = _att_p_pitch.kp * _attitude_error.y;
    rate_target.z = _att_p_yaw.kp * _attitude_error.z;
   // */
    // Controlador P con rate damping (feed-forward)

    // rate_target = P × error - damping × rate_actual
    // El termino de damping reduce oscilaciones en hover
    const float damping_roll = 0.35f;   // Factor de damping (ajustable)
    const float damping_pitch = 0.35f;  // Factor de damping (ajustable)

    //Vector3f rate_target;
    _rate_target2.x = _att_p_roll.kp * _attitude_error.x - damping_roll * _rate_current.x;
    _rate_target2.y = _att_p_pitch.kp * _attitude_error.y - damping_pitch * _rate_current.y;
    _rate_target2.z = _att_p_yaw.kp * _attitude_error.z;  // Yaw sin damping (opcional)


    // Limitar rate target
    constrain_rate_target(rate_target);

    // Actualizar target para rate controller
    set_rate_target(rate_target);
}

void AC_CustomController::constrain_rate_target(Vector3f &rate)
{
    float max_rate = _att_max_rate; // rad/s (parametro configurable)

    rate.x = constrain_float(rate.x, -max_rate, max_rate);
    rate.y = constrain_float(rate.y, -max_rate, max_rate);
    rate.z = constrain_float(rate.z, -max_rate * 0.5f, max_rate * 0.5f);// mas lento en yaw
}

void AC_CustomController::velocity_controller_run(){
    // Solo ejecutar si estamos en modo velocity o superior
    if (_control_mode < VELOCITY_MODE) {
        return;
    }

    // Verificar tiempo desde última actualizacion
      uint32_t now = AP_HAL::millis();
      if (now - _last_velocity_update_ms < 10) {  // 100 Hz max
            return;
        }
      float dt = (now - _last_velocity_update_ms) * 0.001f; // dt en segundos
      _last_velocity_update_ms = now;

    // Actualizar velocidad actual desde AHRS/GPS
    update_position_and_velocity();

    // Calcular errores de velocidad (NED frame)
    _velocity_error = _velocity_target - _velocity_current;

    // ===== CONTROL HORIZONTAL (X, Y) =====

    // PIDs para velocidad horizontal
    float accel_x = run_velocity_pid(_vel_pid_x, _velocity_error.x, dt);
    float accel_y = run_velocity_pid(_vel_pid_y, _velocity_error.y, dt);

    // Convertir aceleracion NED a angulos de actitud (roll, pitch)
    // En pequeños ángulos:
    // accel_x (North) -> pitch (adelante = pitch negativo)
    // accel_y (East) -> roll (derecha = roll positivo)

    const float g = 9.81f;  // m/s²

    // Obtener yaw actual para rotar aceleraciones
    const AP_AHRS &ahrs = AP::ahrs();
    float yaw = ahrs.yaw;

    // Rotar aceleraciones de NED a body frame
    float accel_forward = accel_x * cosf(yaw) + accel_y * sinf(yaw);
    float accel_right = -accel_x * sinf(yaw) + accel_y * cosf(yaw);

    // Convertir a angulos (asumiendo pequeños ángulos)
    float pitch_target = -atanf(accel_forward / g);
    float roll_target = atanf(accel_right / g);

    // ===== RATE LIMITING (Anti-spike) =====
    // Limitar la tasa de cambio del attitude target para evitar transientes violentos
    const float max_angle_rate = radians(100.0f) * dt;  // 120 deg/s máximo

    // Calcular diferencia con target anterior
    float roll_delta = roll_target - _attitude_target.x;
    float pitch_delta = pitch_target - _attitude_target.y;

    // Limitar el cambio
    roll_delta = constrain_float(roll_delta, -max_angle_rate, max_angle_rate);
    pitch_delta = constrain_float(pitch_delta, -max_angle_rate, max_angle_rate);

    // Aplicar cambio limitado
    roll_target = _attitude_target.x + roll_delta;
    pitch_target = _attitude_target.y + pitch_delta;
    // ===== FIN RATE LIMITING =====

    // Limitar ángulos absolutos
    const float max_tilt = radians(30.0f);  // 50 grados max
    pitch_target = constrain_float(pitch_target, -max_tilt, max_tilt);
    roll_target = constrain_float(roll_target, -max_tilt, max_tilt);

    // Yaw se mantiene o se controla por separado
    float yaw_target = _attitude_target.z;  // Mantener yaw actual

    // Actualizar attitude target
    set_attitude_target(roll_target, pitch_target, yaw_target);
    // ===== CONTROL VERTICAL (Z) =====
        // Solo si el control de altura está activo (POSITION_MODE)
        if (_control_mode == POSITION_MODE) {
            // Ejecutar el PID de velocidad Z.
            // _velocity_target.z fue establecido por position_controller_run()
            // La salida es un ajuste de throttle (+/- 0.5f)
            float z_error_corrected = -_velocity_error.z;
            float z_throttle_adj = run_velocity_pid(_vel_pid_z, z_error_corrected, dt);

            // El throttle final es el hover (capturado) + el ajuste del PID
            float new_throttle = _throttle_hover + z_throttle_adj;
            // Actualizar el throttle que usará el rate_controller
            set_throttle(new_throttle);
        }
}

float AC_CustomController::run_velocity_pid(VelocityPID &pid,
                                             float error, float dt)
{
    // Proporcional
    float p_term = pid.kp * error;

    // Integral con CONDITIONAL INTEGRATION (anti-windup inteligente)
    // Solo integrar si el error no es excesivo
    const float error_threshold = 2.0f;  // m/s - no integrar si error > 2 m/s
    if (fabsf(error) < error_threshold) {
        pid.integrator += error * dt;
        pid.integrator = constrain_float(pid.integrator, -pid.imax, pid.imax);
    } else {
        // Error grande: decay del integrador para evitar wind-up
        pid.integrator *= 0.95f;  // Decay suave
    }
    float i_term = pid.ki * pid.integrator;


    // Derivativo con filtrado (similar al rate PID)
    float derivative_raw = (error - pid.last_error) / dt;
    pid.last_error = error;

        // Filtro pasa-bajas de 5 Hz
    const float cutoff_freq = 5.0f;  // Hz (mas bajo que rate controller)
    const float rc = 1.0f / (2.0f * M_PI * cutoff_freq);
    const float alpha = dt / (dt + rc);

     // Aplicar filtro exponencial
    pid.derivative_filtered = alpha * derivative_raw +
                                 (1.0f - alpha) * pid.derivative_filtered;

    float d_term = pid.kd * pid.derivative_filtered;

    // Salida (aceleracion en m/s²)
    float output = p_term + i_term + d_term;
    output = constrain_float(output, -pid.output_max, pid.output_max);

    return output;
}

void AC_CustomController::position_controller_run()
{
    // Solo ejecutar si estamos en modo position
    if (_control_mode != POSITION_MODE) {
        return;
    }

    // ===== BUMPLESS TRANSFER: SKIP PRIMER CICLO =====
    // Si acabamos de transicionar, NO ejecutar position_controller
    // para evitar sobrescribir el velocity_target capturado
    if (_just_transitioned_to_position) {
        _just_transitioned_to_position = false;  // Resetear flag
        return;  // Saltar este ciclo
    }
    // ===== FIN SKIP =====

    // Verificar tiempo desde ultima actualizacion
    uint32_t now = AP_HAL::millis();
    if (now - _last_position_update_ms < 20) {  // 50 Hz max
        return;
    }
    _last_position_update_ms = now;

    // Actualizar posición actual
    update_position_and_velocity();

    // Calcular errores de posicion (NED frame)
    _position_error = _position_target - _position_current;

    // dt para 50 Hz
    const float dt = 0.02f;

    // PIDs para posicion horizontal (X, Y en NED)
    float vel_x = run_position_pid(_pos_pid_x, _position_error.x, dt);
    float vel_y = run_position_pid(_pos_pid_y, _position_error.y, dt);

    // *** MODIFICADO: Calcular vel_z usando el PID de posición Z ***
    float vel_z = run_position_pid(_pos_pid_z, _position_error.z, dt);

    // Crear velocity target
    Vector3f velocity_target(vel_x, vel_y, vel_z);

    // Limitar velocidad
    constrain_velocity_target(velocity_target);

    // Actualizar target para velocity controller
    set_velocity_target(velocity_target);
}

float AC_CustomController::run_position_pid(PositionPID &pid,
                                             float error, float dt)
{
    // Proporcional
    float p_term = pid.kp * error;

    // Integral
    pid.integrator += error * dt;
    pid.integrator = constrain_float(pid.integrator, -pid.imax, pid.imax);
    float i_term = pid.ki * pid.integrator;

    // Derivativo
    float derivative = (error - pid.last_error) / dt;
    float d_term = pid.kd * derivative;
    pid.last_error = error;

    // Salida (velocidad en m/s)
    float output = p_term + i_term + d_term;
    output = constrain_float(output, -pid.output_max, pid.output_max);

    return output;
}

void AC_CustomController::constrain_velocity_target(Vector3f &vel)
{
    // Limitar velocidad horizontal
    float vel_xy = safe_sqrt(vel.x * vel.x + vel.y * vel.y);
    if (vel_xy > _vel_max_xy) {
        float scale = _vel_max_xy / vel_xy;
        vel.x *= scale;
        vel.y *= scale;
    }

    // Limitar velocidad vertical
    if (vel.z < 0) {  // Subiendo (negativo en NED)
        vel.z = MAX(vel.z, -_vel_max_z_up);
    } else {  // Bajando
        vel.z = MIN(vel.z, _vel_max_z_down);
    }
}

void AC_CustomController::constrain_attitude_target(Vector3f &att)
{
    // Limitar roll y pitch
    const float max_angle = radians(25.0f);
    att.x = constrain_float(att.x, -max_angle, max_angle);
    att.y = constrain_float(att.y, -max_angle, max_angle);

    // Wrap yaw
    att.z = wrap_PI(att.z);
}

void AC_CustomController::update_attitude_and_rates(
    const Vector3f &gyro_latest)
{
    // Actualizar rates (ya lo tenemos del gyro)
    _rate_current = gyro_latest;

    // Obtener actitud del AHRS
    const AP_AHRS &ahrs = AP::ahrs();

    _attitude_current.x = ahrs.roll;
    _attitude_current.y = ahrs.pitch;
    _attitude_current.z = ahrs.yaw;
}

void AC_CustomController::update_position_and_velocity()
{
    const AP_AHRS &ahrs = AP::ahrs();

    // ===== POSICIÓN =====

    // Obtener posicion del AHRS (usa EKF que fusiona GPS + baro + IMU)
    Location current_loc;
    if (!ahrs.get_position(current_loc)) {
        // No hay posición válida
        return;
    }

    // Convertir a NED relativo al origen (home position)
    const Location &home = ahrs.get_home();
    Vector2f pos_ne = home.get_distance_NE(current_loc);

    _position_current.x = pos_ne.x;  // North (m)
    _position_current.y = pos_ne.y;  // East (m)

    // Altitud (Down en NED, positivo hacia abajo)
    // current_loc.alt es en cm, relativo al home
    _position_current.z = -(current_loc.alt - home.alt) * 0.01f;  // m

    // ===== VELOCIDAD =====

    // Obtener velocidad del AHRS (NED frame)
    Vector3f velocity_ned;
    if (ahrs.get_velocity_NED(velocity_ned)) {
        _velocity_current = velocity_ned;
    } else {
        // Fallback: derivar de posicion (menos preciso)
        // Por ahora dejamos en cero si no hay velocidad válida
        _velocity_current.zero();
    }
}

void AC_CustomController::body_to_ned_velocity(const Vector3f &body_vel,
                                                Vector3f &ned_vel,
                                                float yaw)
{
    // Matriz de rotación simple (solo yaw, asumiendo roll/pitch pequeños)
    ned_vel.x = body_vel.x * cosf(yaw) - body_vel.y * sinf(yaw);
    ned_vel.y = body_vel.x * sinf(yaw) + body_vel.y * cosf(yaw);
    ned_vel.z = body_vel.z;
}

void AC_CustomController::ned_to_body_velocity(const Vector3f &ned_vel,
                                                Vector3f &body_vel,
                                                float yaw)
{
    // Matriz de rotación inversa
    body_vel.x = ned_vel.x * cosf(yaw) + ned_vel.y * sinf(yaw);
    body_vel.y = -ned_vel.x * sinf(yaw) + ned_vel.y * cosf(yaw);
    body_vel.z = ned_vel.z;
}

void AC_CustomController::mixer_quad_x(float roll, float pitch,
                                        float yaw, float throttle,
                                        float outputs[4])
{
    // Mixer para configuracion X
    // Motor layout:
    //           ^
    //           |
    //     3(CW)  1(CCW)
    //           X
    //     2(CCW) 4(CW)
    outputs[0] = throttle - roll + pitch + yaw;  // Front Right
    outputs[1] = throttle + roll - pitch + yaw;  // Back Left
    outputs[2] = throttle + roll + pitch - yaw;  // Front Left
    outputs[3] = throttle - roll - pitch - yaw;  // Back Right

    // Normalizar y saturar
    for (int i = 0; i < 4; i++) {
        outputs[i] = constrain_float(outputs[i], 0.0f, 1.0f);
    }
}

void AC_CustomController::get_motor_outputs(float outputs[4])
{
    memcpy(outputs, _motor_outputs, sizeof(_motor_outputs));
}


void AC_CustomController::set_attitude_target(float roll, float pitch, float yaw)
{
    _attitude_target.x = roll;
    _attitude_target.y = pitch;
    _attitude_target.z = yaw;
}

void AC_CustomController::set_yaw_target(float yaw)
{
    // Solo actualiza yaw, preserva roll y pitch
    _attitude_target.z = yaw;
}

void AC_CustomController::set_position_target(const Vector3f &position_target)
{
    _position_target = position_target;
}

void AC_CustomController::set_velocity_target(const Vector3f &velocity_target)
{
    _velocity_target = velocity_target;
}

void AC_CustomController::set_throttle(float throttle)
{
    _throttle = constrain_float(throttle, 0.0f, 1.0f);
}

void AC_CustomController::set_rate_target(const Vector3f &rate_target)
{
    _rate_target = rate_target;
}

Vector3f AC_CustomController::get_position_target() const
{
    return _position_target;
}

Vector3f AC_CustomController::get_rate_target() const
{
    return _rate_target;
}
//Logging
void AC_CustomController::log_controller_state()
{

    uint32_t now = AP_HAL::millis();
    if (now - _last_log_update_ms < 50) {  // 20 Hz max
        return;
    }
    _last_log_update_ms = now;

    // Primer paquete: Errores y modo de control (13 campos)
    AP::logger().Write(
        "CCTL",  // Nombre del mensaje
        "TimeUS,Mode,PEX,PEY,PEZ,VEX,VEY,VEZ,"
        "AtER,AtEP,AtEY,RteER,RteEP",
        "s#mmmmmmrrrrr",  // Units
        "F-00000000000",  // Multipliers
        "Q" "B"  // TimeUS, Mode
        "fff"    // Position errors
        "fff"    // Velocity errors
        "fff"    // Attitude errors
        "ff",    // Rate errors (solo 2 por límite)
        AP_HAL::micros64(),
        (uint8_t)_control_mode,
        //_position_error.x,
        //_position_error.y,
        //_position_error.z,
        //_velocity_error.x,
        _rate_target.x,
        _rate_target.y,
        _rate_target2.x,
        _rate_target2.y,
        _velocity_error.y,
        _velocity_error.z,
        _attitude_error.x,
        _attitude_error.y,
        _attitude_error.z,
        _rate_error.x,
        _rate_error.y
    );

    // Segundo paquete: Rate error Z, Motores y Throttle (7 campos)
    AP::logger().Write(
            "CCT2",
            "TimeUS,RateEZ,M1,M2,M3,M4,Thr,PosX,PosY,PosZ,VelX,VelY,VelZ",
            "sr----mmmnnn",  // Units: s=seg, r=rad/s, -=adimen, m=metros, n=m/s
            "F-00000000000", // Multipliers (1 por cada campo de datos float)
            "Q"      // TimeUS
            "f"      // Rate error Z
            "ffff"   // Motor outputs
            "f"      // Throttle
            "fff"    // Position Current X,Y,Z
            "fff",   // Velocity Current X,Y,Z
            AP_HAL::micros64(),
            _rate_error.z,
            _motor_outputs[0],
            _motor_outputs[1],
            _motor_outputs[2],
            _motor_outputs[3],
            _throttle,
            // Nuevos datos para depurar signos:
            _position_current.x,
            _position_current.y,
            _position_current.z,
            _velocity_current.x,
            _velocity_current.y,
            _velocity_current.z
        );
}
