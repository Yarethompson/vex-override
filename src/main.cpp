#include "main.h" // Incluye las librerías de PROS (motores, controles, LCD, etc.)

// Función que se ejecuta cuando se presiona el botón central de la pantalla LCD
void on_center_button() {
	static bool pressed = false;  // Variable estática: recuerda su valor entre llamadas (empieza en false)
	pressed = !pressed;           // Invierte el estado (true <-> false) cada vez que se presiona

	if (pressed) {
		// Si ahora está en true, muestra un mensaje en la línea 2 de la LCD
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		// Si ahora está en false, borra el texto de la línea 2
		pros::lcd::clear_line(2);
	}
}

// Función de inicialización (se ejecuta una sola vez al arrancar el robot)
void initialize() {
	pros::lcd::initialize();                    // Enciende y prepara la pantalla LCD del Brain
	pros::lcd::set_text(1, "Hello ZERO-OHMS!"); // Escribe el mensaje de bienvenida en la línea 1

	// Le dice a la LCD qué función ejecutar cuando se presione el botón central
	pros::lcd::register_btn1_cb(on_center_button);
}

// Función que se ejecuta cuando el robot está deshabilitado (no se usa, está vacía)
void disabled() {}

// Función de inicialización de competencia (no se usa, está vacía)
void competition_initialize() {}

// ========== AUTÓNOMO ==========

// Devuelve true si el motor ya llegó (casi) a su posición objetivo
// m = el motor a revisar, tolerancia = qué tan cerca cuenta como "llegó" (en counts)
bool llego(pros::Motor& m, double tolerancia = 10) {
	// FÓRMULA: |posición actual - posición objetivo| <= tolerancia
	// fabs() saca el valor absoluto (para que no importe si falta o se pasó)
	// Ejemplo: actual = 305, objetivo = 310 -> |305-310| = 5 -> 5 <= 10 -> true (llegó)
	return fabs(m.get_position() - m.get_target_position()) <= tolerancia;
}

// Función de modo autónomo (el robot se mueve solo)
void autonomous() {
	// Motores del chasis (el número negativo significa que el motor está invertido)
	pros::Motor left_front({1});   // Motor delantero izquierdo, puerto 1
	pros::Motor left_back({-4});   // Motor trasero izquierdo, puerto 4 (invertido)
	pros::Motor right_front({-2}); // Motor delantero derecho, puerto 2 (invertido)
	pros::Motor right_back({3});   // Motor trasero derecho, puerto 3

	// Motores de los mecanismos
	pros::Motor cascade1(7);       // Primer motor de la cascade (elevador), puerto 7
	pros::Motor cascade2(8);       // Segundo motor de la cascade, puerto 8
	pros::Motor garra({5});        // Motor de la garra, puerto 5

	// Configuración de todos los motores (el ciclo for repite lo mismo para cada uno)
	// "m" apunta a un motor distinto en cada vuelta del ciclo
	for (pros::Motor* m : {&left_front, &left_back, &right_front, &right_back,
	                       &cascade1, &cascade2, &garra}) {
		m->set_gearing(pros::E_MOTOR_GEAR_GREEN);           // Cartucho verde (200 RPM)
		m->set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS); // Mide la posición en counts (ticks del encoder)
		m->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);        // Al parar, el motor mantiene su posición
		m->tare_position();                                 // Pone la posición actual como 0
	}

	// Función "mover": mueve los 4 motores del chasis y ESPERA a que lleguen (o a que pase el timeout)
	// lf, lb, rf, rb = counts a mover cada motor; vel = velocidad; pausa_ms = pausa final (por defecto 50 ms)
	auto mover = [&](int lf, int lb, int rf, int rb, int vel, int pausa_ms = 50) {
		left_front.move_relative(lf, vel);   // Da la orden al motor delantero izquierdo (no bloquea)
		left_back.move_relative(lb, vel);    // Da la orden al motor trasero izquierdo
		right_front.move_relative(rf, vel);  // Da la orden al motor delantero derecho
		right_back.move_relative(rb, vel);   // Da la orden al motor trasero derecho

		const uint32_t TIMEOUT_MS = 2000;    // Tiempo máximo de espera: 2 segundos (por si el robot se atora)
		uint32_t inicio = pros::millis();    // Guarda la hora (en ms) en que empezó a esperar
		// FÓRMULA: tiempo transcurrido = hora actual - hora de inicio
		// Mientras no hayan pasado 2000 ms, sigue esperando
		while (pros::millis() - inicio < TIMEOUT_MS) {
			// Si los 4 motores ya llegaron a su objetivo, sale del ciclo
			if (llego(left_front) && llego(left_back) &&
			    llego(right_front) && llego(right_back)) break;
			pros::delay(10);                 // Espera 10 ms antes de volver a revisar (no satura el Brain)
		}
		pros::delay(pausa_ms); // Pequeña pausa para que el robot se asiente antes del siguiente movimiento
	};

	// ACCIÓN: sube/baja la cascade a una altura (esperar = false -> no espera a que llegue)
	// altura = posición en counts, vel = velocidad
	auto mover_cascade = [&](int altura, int vel, bool esperar = true) {
		cascade1.move_absolute(altura, vel);  // Mueve el primer motor a la altura indicada
		cascade2.move_absolute(-altura, vel); // El segundo va invertido, por eso el signo negativo
		if (!esperar) return;                 // Si no se quiere esperar, termina aquí y el código sigue

		uint32_t inicio = pros::millis();     // Guarda la hora de inicio de la espera
		// Espera máximo 2000 ms (hora actual - inicio < 2000)
		while (pros::millis() - inicio < 2000) {
			if (llego(cascade1) && llego(cascade2)) break; // Sale cuando ambos motores llegaron
			pros::delay(10);                  // Revisa cada 10 ms
		}
	};

	// ACCIÓN: cierra (127) o abre (0) la garra y espera
	// cerrar = true -> cierra, cerrar = false -> abre
	auto mover_garra = [&](bool cerrar) {
		garra.move_absolute(cerrar ? 127 : 0, 100); // Si cerrar es true va a 127 counts, si no va a 0. Velocidad 100

		uint32_t inicio = pros::millis();     // Guarda la hora de inicio de la espera
		// Espera máximo 1000 ms (1 segundo)
		while (pros::millis() - inicio < 1000) {
			if (llego(garra)) break;          // Sale cuando la garra llegó
			pros::delay(10);                  // Revisa cada 10 ms
		}
	};

	// ===== SECUENCIA DE MOVIMIENTOS (mismos valores que tenías) =====
	// Formato: mover(lf, lb, rf, rb, velocidad, pausa opcional)
	// Counts positivos o negativos cambian el sentido de giro de cada motor
	mover( 310, -310,  310, -310, 150);       // Movimiento 1: avance / giro inicial
	mover( 300, -300, -300,  300, 130);       // Movimiento 2: otro desplazamiento / giro
	mover( 270, -270,  270, -270, 150);       // Movimiento 3
	mover(-210,  210, -210,  210, 150);       // Movimiento 4
	mover(-330,  330,  330, -330, 130, 150);  // Movimiento 5 (pausa final de 150 ms)
	mover( 810, -810,  810, -810, 160);       // Movimiento 6: el más largo

	// ===== ACCIONES (descomenta y pon donde las necesites) =====
	// mover_garra(true);                  // Cierra la garra y espera
	// mover_cascade(2400, 200);           // Sube la cascade al nivel 2 y espera
	// mover_garra(false);                 // Suelta (abre la garra)
	// mover_cascade(0, 100);              // Baja la cascade a 0

	// Dos cosas a la vez: sube la cascade mientras el chasis avanza
	// mover_cascade(2400, 200, false);    // Empieza a subir, NO espera
	// mover(270, -270, 270, -270, 150);   // El chasis avanza al mismo tiempo
}

// ========== CONSTANTES DE RAMPA (suavizado de velocidad) ==========
// Cada constante es cuánta velocidad se suma/resta en cada ciclo de 20 ms
const float RAMP_ACELERAR       = 3.0f;  // Qué tan rápido sube la velocidad al acelerar
const float RAMP_FRENAR         = 17.0f; // Qué tan rápido baja la velocidad al frenar (más brusco que acelerar)
const float RAMP_GIRO_ACELERAR  = 3.2f;  // Aceleración específica para giros
const float RAMP_GIRO_FRENAR    = 14.0f; // Frenado específico para giros

// Función que limita un valor entre -127 y 127 (rango de potencia de los motores VEX)
int limitar127(int valor) {
	if (valor > 127)  return 127;   // Si se pasa del máximo, lo deja en 127
	if (valor < -127) return -127;  // Si se pasa del mínimo, lo deja en -127
	return valor;                   // Si está dentro del rango, lo devuelve igual
}

// Función de rampa: suaviza el cambio de velocidad para que no sea brusco
// actual = velocidad actual, objetivo = velocidad deseada
float rampa(float actual, float objetivo, float paso_acelerar, float paso_frenar) {
	// FÓRMULA: está acelerando si objetivo y actual tienen el mismo signo (objetivo * actual >= 0)
	// Y además el objetivo es mayor en valor absoluto que la velocidad actual
	// Ejemplo: actual = 20, objetivo = 80 -> 80*20 >= 0 y |80| > |20| -> acelerando
	bool acelerando = (objetivo * actual >= 0) && (fabsf(objetivo) > fabsf(actual));
	float paso = acelerando ? paso_acelerar : paso_frenar; // Elige el paso según si acelera o frena

	// Aproxima la velocidad actual hacia el objetivo de forma gradual, un paso a la vez
	if (objetivo > actual + paso) return actual + paso; // Falta mucho para subir: sube un paso
	if (objetivo < actual - paso) return actual - paso; // Falta mucho para bajar: baja un paso
	return objetivo; // Si está a menos de un paso, llega al objetivo exacto
}

// Función de control del conductor (modo teleoperado)
void opcontrol() {
	// Controladores
	pros::Controller master(pros::E_CONTROLLER_MASTER);   // Controlador principal (chasis y cascade)
	pros::Controller partner(pros::E_CONTROLLER_PARTNER); // Controlador secundario (garra)

	// Motores del chasis (misma configuración que en autonomous)
	pros::Motor left_front({1});    // Delantero izquierdo, puerto 1
	pros::Motor left_back({-4});    // Trasero izquierdo, puerto 4 (invertido)
	pros::Motor right_front({-2});  // Delantero derecho, puerto 2 (invertido)
	pros::Motor right_back({3});    // Trasero derecho, puerto 3

	// Motor de la cascade (elevador / sistema de elevación)
	pros::Motor Cascade(7);                                   // Motor en el puerto 7
	Cascade.set_gearing(pros::E_MOTOR_GEAR_GREEN);            // Cartucho verde (200 RPM)
	Cascade.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);  // Posición en counts
	Cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);         // Mantiene la posición al parar
	Cascade.tare_position();                                  // Pone la posición actual como 0


	pros:: Motor Cascade2(8);                                  // Segundo motor de la cascade, puerto 8
	Cascade2.set_gearing(pros::E_MOTOR_GEAR_GREEN);            // Cartucho verde
	Cascade2.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);  // Posición en counts
	Cascade2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);         // Mantiene la posición al parar
	Cascade2.tare_position();                                  // Pone la posición actual como 0
	// Motor secundario de la cascade (si se usa un sistema con dos motores)

	// Motor de la garra
	pros::Motor Garra({5});                                   // Motor en el puerto 5
	Garra.set_gearing(pros::E_MOTOR_GEAR_GREEN);              // Cartucho verde
	Garra.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);    // Posición en counts
	Garra.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);           // Mantiene la posición al parar
	Garra.tare_position(); // Reinicia la posición de la garra a 0

	// Configura el freno de los motores del chasis (mantienen posición al parar)
	left_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	left_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	right_front.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	right_back.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

	bool GARRA = false;          // Estado de la garra (false = abierta, true = cerrada)
	float dir_actual  = 0;       // Velocidad actual de avance/retroceso (con rampa)
	float turn_actual = 0;       // Velocidad actual de giro (con rampa)

	// Alturas predefinidas de la cascade (en counts del encoder)
	// Cada nivel sube 1200 counts. FÓRMULA: altura = nivel * 1200
	// Índice:               0    1    2    3    4
	int alturas_cascade[] = {0, 1200, 2400, 3600, 4800};
	int Cascade_value = 0; // Nivel actual de la cascade (0 = abajo, 4 = arriba)

	// ========== BUCLE PRINCIPAL DE CONTROL ==========
	while (true) { // Se repite para siempre mientras el robot esté en modo manual

		// ----- CONTROL DE LA GARRA -----
		// Botón R1 del partner: abre/cierra la garra (toggle)
		// get_digital_new_press solo da true en el instante en que se presiona (no mientras se mantiene)
		if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
			GARRA = !GARRA; // Cambia el estado (abierta <-> cerrada)
			if (GARRA) {
				Garra.move_absolute(127, 100); // Cierra la garra (va a la posición 127 a velocidad 100)
			} else {
				Garra.move_absolute(0, 100);   // Abre la garra (vuelve a la posición 0)
			}
		}

		// ----- CONTROL DE LA CASCADE (ELEVADOR) -----
		// Botón A del master: sube un nivel
		if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
			if (Cascade_value < 4) { // Solo sube si no está ya en el nivel más alto
				Cascade_value += 1;  // Pasa al siguiente nivel
				Cascade.move_absolute(alturas_cascade[Cascade_value], 270);   // Sube el primer motor a la altura del nivel
				Cascade2.move_absolute(-alturas_cascade[Cascade_value], 270); // El segundo va invertido (signo negativo)
			}
		}
		// Botón B del master: baja un nivel
		else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
			if (Cascade_value > 0) { // Solo baja si no está ya en el nivel 0
				Cascade_value -= 1;  // Pasa al nivel anterior
				Cascade.move_absolute(alturas_cascade[Cascade_value], 100);   // Baja el primer motor (más lento, 100)
				Cascade2.move_absolute(-alturas_cascade[Cascade_value], 100); // El segundo va invertido
			}
		}
		// Botón L1 del master: baja completamente a la posición 0
		else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			Cascade_value = 0; // Regresa el contador de nivel a 0
			Cascade.move_absolute(alturas_cascade[0], 100);   // Baja el primer motor hasta 0
			Cascade2.move_absolute(-alturas_cascade[0], 100); // El segundo también (con signo negativo, igual que arriba)
		}

		// ----- CONTROL DEL CHASIS -----
		// Lee los joysticks del controlador principal (valores de -127 a 127)
		int dir_objetivo  = master.get_analog(ANALOG_LEFT_Y);  // Stick izquierdo Y -> avance/retroceso
		int turn_objetivo = master.get_analog(ANALOG_RIGHT_X); // Stick derecho X -> giro

		// Aplica rampa para suavizar la aceleración y el frenado
		dir_actual  = rampa(dir_actual,  dir_objetivo,  RAMP_ACELERAR,      RAMP_FRENAR);
		turn_actual = rampa(turn_actual, turn_objetivo, RAMP_GIRO_ACELERAR, RAMP_GIRO_FRENAR);

		// Calcula la potencia de cada lado del chasis (mezcla de avance + giro)
		// FÓRMULA (arcade drive): izquierda = -avance + giro, derecha = -avance - giro
		// El signo negativo del avance compensa el cableado del robot
		// roundf redondea el decimal al entero más cercano y limitar127 evita pasarse del rango
		int left_power  = limitar127((int)roundf(-dir_actual + turn_actual));
		int right_power = limitar127((int)roundf(-dir_actual - turn_actual));

		// Envía la potencia a los motores (con signos invertidos según el cableado)
		left_front.move(-left_power);   // Delantero izquierdo con signo invertido
		left_back.move(left_power);     // Trasero izquierdo

		right_front.move(-right_power); // Delantero derecho con signo invertido
		right_back.move(right_power);   // Trasero derecho

		pros::delay(20); // Pequeña pausa para no saturar el Brain (20 ms ≈ 50 Hz)
	}
}