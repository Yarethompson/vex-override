#include "main.h"

// Función que se ejecuta cuando se presiona el botón central de la pantalla LCD
void on_center_button() {
	static bool pressed = false;  // Variable estática que recuerda si el botón ya estaba presionado
	pressed = !pressed;           // Invierte el estado (true <-> false)

	if (pressed) {
		// Si se acaba de presionar, muestra un mensaje en la línea 2 de la LCD
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		// Si se suelta, borra el texto de la línea 2
		pros::lcd::clear_line(2);
	}
}

// Función de inicialización (se ejecuta una sola vez al arrancar el robot)
void initialize() {
	pros::lcd::initialize();                    // Inicializa la pantalla LCD del Brain
	pros::lcd::set_text(1, "Hello ZERO-OHMS!"); // Muestra un mensaje de bienvenida en la línea 1

	// Registra la función que se ejecutará cuando se presione el botón central
	pros::lcd::register_btn1_cb(on_center_button);
}

// Función que se ejecuta cuando el robot está deshabilitado (no se usa)
void disabled() {}

// Función de inicialización de competencia (no se usa)
void competition_initialize() {}

// Función de modo autónomo (el robot se mueve solo)
void autonomous() {
	// Definición de los 4 motores del chasis
	// Los números negativos indican que el motor está invertido
	pros::Motor left_front({1});   // Motor delantero izquierdo (puerto 1)
	pros::Motor left_back({-4});   // Motor trasero izquierdo (puerto 4, invertido)
	pros::Motor right_front({-2}); // Motor delantero derecho (puerto 2, invertido)
	pros::Motor right_back({3});   // Motor trasero derecho (puerto 3)

	// Configuración del motor delantero izquierdo
	left_front.set_gearing(pros::E_MOTOR_GEAR_GREEN);          // Cartucho verde (200 RPM)
	left_front.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS); // Unidades en counts (ticks del encoder)
	left_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);        // Freno en modo HOLD (mantiene posición)

	// Configuración del motor trasero izquierdo
	left_back.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	left_back.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	left_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// Configuración del motor delantero derecho
	right_front.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	right_front.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	right_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// Configuración del motor trasero derecho
	right_back.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	right_back.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	right_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// Reinicia la posición de los encoders a 0
	left_front.tare_position();
	left_back.tare_position();
	right_front.tare_position();
	right_back.tare_position();

	// ========== SECUENCIA DE MOVIMIENTOS AUTÓNOMOS ==========
	// Nota: move_relative mueve el motor una cierta cantidad de counts relativos a su posición actual

	// Movimiento 1: Avance / giro inicial
	left_front.move_relative(310, 150);   // Mueve 310 counts a velocidad 150
	left_back.move_relative(-310, 150);
	right_front.move_relative(310, 150);
	right_back.move_relative(-310, 150);
	pros::delay(300); // Espera 300 ms a que terminen de moverse

	// Movimiento 2: Otro desplazamiento / giro
	left_front.move_relative(370, 130);
	left_back.move_relative(-370, 130);
	right_front.move_relative(-370, 130);
	right_back.move_relative(370, 130);
	pros::delay(300);

	// Movimiento 3
	left_front.move_relative(270, 150);
	left_back.move_relative(-270, 150);
	right_front.move_relative(270, 150);
	right_back.move_relative(-270, 150);
	pros::delay(300);

	// Movimiento 4
	left_front.move_relative(-210, 150);
	left_back.move_relative(210, 150);
	right_front.move_relative(-210, 150);
	right_back.move_relative(210, 150);
	pros::delay(300);

	// Movimiento 5
	left_front.move_relative(-330, 130);
	left_back.move_relative(330, 130);
	right_front.move_relative(330, 130);
	right_back.move_relative(-330, 130);
	pros::delay(500); // Espera un poco más (500 ms)

	// Movimiento 6: Movimiento final más largo
	left_front.move_relative(810, 160);
	left_back.move_relative(-810, 160);
	right_front.move_relative(810, 160);
	right_back.move_relative(-810, 160);
}

// ========== CONSTANTES DE RAMPA (suavizado de velocidad) ==========
const float RAMP_ACELERAR       = 2.9f;  // Qué tan rápido sube la velocidad al acelerar
const float RAMP_FRENAR         = 17.0f; // Qué tan rápido baja la velocidad al frenar
const float RAMP_GIRO_ACELERAR  = 3.1f;  // Aceleración específica para giros
const float RAMP_GIRO_FRENAR    = 14.0f; // Frenado específico para giros

// Función que limita un valor entre -127 y 127 (rango de potencia de los motores VEX)
int limitar127(int valor) {
	if (valor > 127)  return 127;
	if (valor < -127) return -127;
	return valor;
}

// Función de rampa: suaviza el cambio de velocidad para que no sea brusco
// actual = velocidad actual, objetivo = velocidad deseada
float rampa(float actual, float objetivo, float paso_acelerar, float paso_frenar) {
	// Detecta si se está acelerando (mismo sentido y el objetivo es mayor en valor absoluto)
	bool acelerando = (objetivo * actual >= 0) && (fabsf(objetivo) > fabsf(actual));
	float paso = acelerando ? paso_acelerar : paso_frenar; // Elige el paso según si acelera o frena

	// Aproxima la velocidad actual hacia el objetivo de forma gradual
	if (objetivo > actual + paso) return actual + paso;
	if (objetivo < actual - paso) return actual - paso;
	return objetivo; // Si está muy cerca, llega al objetivo exacto
}

// Función de control del conductor (modo teleoperado)
void opcontrol() {
	// Controladores
	pros::Controller master(pros::E_CONTROLLER_MASTER);   // Controlador principal (chasis)
	pros::Controller partner(pros::E_CONTROLLER_PARTNER); // Controlador secundario (mecanismos)

	// Motores del chasis (misma configuración que en autonomous)
	pros::Motor left_front({1});
	pros::Motor left_back({-4});
	pros::Motor right_front({-2});
	pros::Motor right_back({3});

	// Motor de la cascade (elevador / sistema de elevación)
	pros::Motor Cascade(7);
	Cascade.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	Cascade.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	Cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Cascade.tare_position();


	pros:: Motor Cascade2(8);
	Cascade2.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	Cascade2.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	Cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Cascade2.tare_position();
	// Motor secundario de la cascade (si se usa un sistema con dos motores)

	// Motor de la garra
	pros::Motor Garra({5});
	Garra.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	Garra.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	Garra.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Garra.tare_position(); // Reinicia la posición de la garra a 0

	// Configura el freno de los motores del chasis
	left_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	left_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	right_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	right_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	// Configuración del motor Cascade
	Cascade.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	Cascade.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	Cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Cascade.tare_position(); // Reinicia la posición de la cascade a 0

	bool GARRA = false;          // Estado de la garra (abierta/cerrada)
	float dir_actual  = 0;       // Velocidad actual de avance/retroceso (con rampa)
	float turn_actual = 0;       // Velocidad actual de giro (con rampa)

	// Alturas predefinidas de la cascade (en counts del encoder)
	// Índice:               0    1    2    3    4
	int alturas_cascade[] = {0, 1700, 3400, 4900, 7100};
	int Cascade_value = 0; // Nivel actual de la cascade (0 = abajo, 4 = arriba)

	// ========== BUCLE PRINCIPAL DE CONTROL ==========
	while (true) {

		// ----- CONTROL DE LA GARRA -----
		// Botón R1 del partner: abre/cierra la garra (toggle)
		if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
			GARRA = !GARRA; // Cambia el estado
			if (GARRA) {
				Garra.move_absolute(127, 100); // Cierra la garra (posición 127)
			} else {
				Garra.move_absolute(0, 100);   // Abre la garra (posición 0)
			}
		}

		// ----- CONTROL DE LA CASCADE (ELEVADOR) -----
		// Botón A del partner: sube un nivel
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
			if (Cascade_value < 4) {
				Cascade_value += 1;
				Cascade.move_absolute(alturas_cascade[Cascade_value], 200);
				Cascade2.move_absolute(-alturas_cascade[Cascade_value], 200); // Mueve el segundo motor de la cascade si se usa
			}
		}
		// Botón Y del partner: baja un nivel
		else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
			if (Cascade_value > 0) {
				Cascade_value -= 1;
				Cascade.move_absolute(alturas_cascade[Cascade_value], 200);
				Cascade2.move_absolute(-alturas_cascade[Cascade_value], 200);
			}
		}
		// Botón L1 del partner: baja completamente a la posición 0
		else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			Cascade_value = 0;
			Cascade.move_absolute(alturas_cascade[0], 200);
			Cascade2.move_absolute(alturas_cascade[0], 200);
		}

		// ----- CONTROL DEL CHASIS -----
		// Lee los joysticks del controlador principal
		int dir_objetivo  = master.get_analog(ANALOG_LEFT_Y);  // Stick izquierdo Y → avance/retroceso
		int turn_objetivo = master.get_analog(ANALOG_RIGHT_X); // Stick derecho X → giro

		// Aplica rampa para suavizar la aceleración y el frenado
		dir_actual  = rampa(dir_actual,  dir_objetivo,  RAMP_ACELERAR,      RAMP_FRENAR);
		turn_actual = rampa(turn_actual, turn_objetivo, RAMP_GIRO_ACELERAR, RAMP_GIRO_FRENAR);

		// Calcula la potencia de cada lado del chasis (mezcla de avance + giro)
		int left_power  = limitar127((int)roundf(-dir_actual + turn_actual));
		int right_power = limitar127((int)roundf(-dir_actual - turn_actual));

		// Envía la potencia a los motores (con signos invertidos según el cableado)
		left_front.move(-left_power);
		left_back.move(left_power);

		right_front.move(-right_power);
		right_back.move(right_power);

		pros::delay(20); // Pequeña pausa para no saturar el Brain (20 ms ≈ 50 Hz)
	}
}