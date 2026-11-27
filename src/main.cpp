#include "main.h" // Librerías de PROS
#include <cmath>
#include <vector>

//Drive: 4 motores verdes (2 por lado, en MotorGroup)
//Brazo doble reversa (DR4B): 2 motores rojos, engrane 36 -> 84
//Garra: 1 motor verde

//Drive
pros::MotorGroup drive_izq({-1, -4});    //izquierda: delantero 1, trasero 4
pros::MotorGroup drive_der({2, 3});  //derecha: delantero 2, trasero 3

//DR4B
pros::Motor cascade1(7);	//lado derecho
pros::Motor cascade2(8);	//lado izquierdo

//Garra
pros::Motor garra(5);

//Sentido de cada motor del brazo.
const int DIR_C1 = -1;
const int DIR_C2 =  1;

//Velocidades del brazo (RPM, rojo máx. 100)
const int LIFT_VEL_SUBIR = 75;
const int LIFT_VEL_BAJAR = 60;

//Alturas de cada nivel (counts del motor)
//Nivel:                       0    1    2    3    4
const int alturas_cascade[] = {0, 1310, 2010, 2700};
const int NIVEL_MAX = 3;
const int NUM_NIVELES = NIVEL_MAX + 1;

//Drive más lento con el brazo alto
const double ALTURA_LENTO = 1600;	//counts
const float  FACTOR_LENTO = 0.6f;	//60 %

//Garra
const int GARRA_LIMITE_MA = 1900;	//límite de corriente (mA)
const int GARRA_CERRAR    = 90;		//potencia para cerrar (si abre, poner -60)

//Funciones del brazo

//Modo de freno de los 2 motores
void lift_freno(pros::motor_brake_mode_e_t modo) {
	cascade1.set_brake_mode(modo);
	cascade2.set_brake_mode(modo);
}

//Mueve el brazo a una altura (positivo = arriba)
void lift_a_altura(double altura, int vel) {
	lift_freno(pros::E_MOTOR_BRAKE_HOLD);
	cascade1.move_absolute(DIR_C1 * altura, vel);
	cascade2.move_absolute(DIR_C2 * altura, vel);
}

//Suelta el brazo abajo para que no gaste corriente
void lift_descansar() {
	lift_freno(pros::E_MOTOR_BRAKE_COAST);
	cascade1.brake();
	cascade2.brake();
}

//Altura actual (promedio de los 2 motores)
double lift_altura() {
	return (DIR_C1 * cascade1.get_position() +
	        DIR_C2 * cascade2.get_position()) / 2.0;
}

//Temperatura del motor más caliente
double lift_temp_max() {
	return fmax(cascade1.get_temperature(), cascade2.get_temperature());
}

//Nivel más cercano a una altura
int nivel_mas_cercano(double altura) {
	int mejor = 0;
	for (int i = 1; i < NUM_NIVELES; i++) {
		if (fabs(altura - alturas_cascade[i]) < fabs(altura - alturas_cascade[mejor])) mejor = i;
	}
	return mejor;
}

//Funciones generales

//true si el motor ya llegó
bool llego(pros::Motor& m, double tolerancia = 10) {
	return fabs(m.get_position() - m.get_target_position()) <= tolerancia;
}

//true si todo el grupo ya llegó
bool llego_grupo(pros::MotorGroup& g, double tolerancia = 10) {
	std::vector<double> pos = g.get_position_all();
	std::vector<double> obj = g.get_target_position_all();
	for (size_t i = 0; i < pos.size() && i < obj.size(); i++) {
		if (fabs(pos[i] - obj[i]) > tolerancia) return false;
	}
	return true;
}

//Abre o cierra la garra
void garra_set(bool cerrar) {
	if (cerrar) garra.move(GARRA_CERRAR);	//cierra con potencia
	else        garra.move_absolute(0, 100);	//abre (posición 0)
}

//LCD
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) pros::lcd::set_text(2, "I was pressed!");
	else         pros::lcd::clear_line(2);
}

//Initialize: configura y pone en 0 al encender (brazo abajo, garra abierta)
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello ZERO-OHMS!");
	pros::lcd::register_btn1_cb(on_center_button);

	//Drive: verde
	for (pros::MotorGroup* g : {&drive_izq, &drive_der}) {
		g->set_gearing_all(pros::E_MOTOR_GEAR_GREEN);
		g->set_encoder_units_all(pros::E_MOTOR_ENCODER_COUNTS);
		g->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
		g->tare_position_all();
	}

	//Brazo: rojo
	for (pros::Motor* m : {&cascade1, &cascade2}) {
		m->set_gearing(pros::E_MOTOR_GEAR_RED);
		m->set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
		m->set_brake_mode(pros::E_MOTOR_BRAKE_COAST);	//descansa abajo
		m->tare_position();
	}

	//Garra: verde con límite de corriente
	garra.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	garra.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	garra.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	garra.set_current_limit(GARRA_LIMITE_MA);
	garra.tare_position();
}

void disabled() {}
void competition_initialize() {}

//Autónomo
void autonomous() {
	//Tiempos máximos de espera (por si el robot se atora)
	const uint32_t TIMEOUT_DRIVE   = 2000;	//ms
	const uint32_t TIMEOUT_CASCADE = 2500;	//ms
	const uint32_t TIMEOUT_GARRA   = 1000;	//ms

	//Espera hasta que "listo()" sea true o se acabe el tiempo
	auto esperar = [&](auto listo, uint32_t timeout_ms) {
		uint32_t inicio = pros::millis();
		while (pros::millis() - inicio < timeout_ms) {
			if (listo()) break;
			pros::delay(10);
		}
	};

	//Mover: cada lado lo que le digas (izq, der, vel, pausa)
	auto mover = [&](double izq, double der, int vel, int pausa_ms = 50) {
		drive_izq.move_relative(izq, vel);
		drive_der.move_relative(der, vel);
		esperar([&] { return llego_grupo(drive_izq) && llego_grupo(drive_der); }, TIMEOUT_DRIVE);
		pros::delay(pausa_ms);	//que se asiente
	};

	//Atajos para no escribir los signos
	auto avanzar = [&](double counts, int vel, int pausa_ms = 50) {
		mover(counts, counts, vel, pausa_ms);	//(-) retrocede
	};
	auto girar = [&](double counts, int vel, int pausa_ms = 50) {
		mover(counts, -counts, vel, pausa_ms);	//(-) gira al otro lado
	};

	//Brazo a un nivel (esperar = false para que siga el código)
	auto mover_cascade = [&](int nivel, int vel, bool esperar_llegar = true) {
		lift_a_altura(alturas_cascade[nivel], vel);
		if (!esperar_llegar) return;
		esperar([&] { return llego(cascade1, 20) && llego(cascade2, 20); },
		        TIMEOUT_CASCADE);
		if (nivel == 0) lift_descansar();	//abajo: soltar
	};

	//Garra: cierra (true) o abre (false) y espera
	auto mover_garra = [&](bool cerrar) {
		garra_set(cerrar);
		if (cerrar) pros::delay(400);	//tiempo para que apriete
		else        esperar([&] { return llego(garra); }, TIMEOUT_GARRA);
	};

	//Evita avisos por lambdas que aún no se usan
	(void)avanzar; (void)girar; (void)mover_cascade; (void)mover_garra;

	//Secuencia
	mover( 310,  310, 150);			//mov 1
	mover( 300, -300, 130);			//mov 2
	mover( 270,  270, 150);			//mov 3
	mover(-210, -210, 150);			//mov 4
	mover(-330,  330, 130, 150);	//mov 5
	mover( 810,  810, 160);			//mov 6

	//Ejemplos (descomentar)
	// avanzar(300, 150);				//derecho
	// girar(200, 130);					//sobre su eje
	// mover(400, 200, 150);			//curva

	// mover_garra(true);				//cierra
	// mover_cascade(2, LIFT_VEL_SUBIR);	//sube a nivel 2
	// mover_garra(false);				//abre
	// mover_cascade(0, LIFT_VEL_BAJAR);	//baja

	// mover_cascade(2, LIFT_VEL_SUBIR, false);	//sube sin esperar
	// avanzar(270, 150);						//mientras avanza
}

//Rampa
const float RAMP_ACELERAR      = 13.0f;
const float RAMP_FRENAR        = 17.0f;
const float RAMP_GIRO_ACELERAR = 13.2f;
const float RAMP_GIRO_FRENAR   = 14.0f;

//Limita entre -127 y 127
int limitar127(int valor) {
	if (valor > 127)  return 127;
	if (valor < -127) return -127;
	return valor;
}

//Suaviza el cambio de velocidad
float rampa(float actual, float objetivo, float paso_acelerar, float paso_frenar) {
	bool acelerando = (objetivo * actual >= 0) && (fabsf(objetivo) > fabsf(actual));
	float paso = acelerando ? paso_acelerar : paso_frenar;
	if (objetivo > actual + paso) return actual + paso;
	if (objetivo < actual - paso) return actual - paso;
	return objetivo;
}

//Teleop
//Stick izq Y = avanzar | Stick der X = girar
//A = sube nivel | B = baja nivel | L1 = hasta abajo | R1 = garra
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	pros::Controller partner(pros::E_CONTROLLER_PARTNER);

	bool GARRA = garra.get_position() > 60;	//estado real de la garra
	float dir_actual  = 0;
	float turn_actual = 0;

	int Cascade_value = nivel_mas_cercano(lift_altura());	//nivel inicial

	bool bajando_a_cero = false;	//true cuando va al nivel 0
	int ciclo_ctrl = 0;
	int ciclo_lcd  = 0;

	while (true) {
		//Garra (R1)
		if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
			GARRA = !GARRA;
			garra_set(GARRA);
		}

		//A: sube un nivel
		if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
			if (Cascade_value < NIVEL_MAX) {
				Cascade_value += 1;
				lift_a_altura(alturas_cascade[Cascade_value], LIFT_VEL_SUBIR);
				bajando_a_cero = false;
			}
		}
		//B: baja un nivel
		else if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
			if (Cascade_value > 0) {
				Cascade_value -= 1;
				lift_a_altura(alturas_cascade[Cascade_value], LIFT_VEL_BAJAR);
				bajando_a_cero = (Cascade_value == 0);
			}
		}
		//L1: hasta abajo
		else if (partner.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			Cascade_value = 0;
			lift_a_altura(alturas_cascade[0], LIFT_VEL_BAJAR);
			bajando_a_cero = true;
		}

		//Ya abajo: soltar el brazo
		if (bajando_a_cero && lift_altura() < 15) {
			lift_descansar();
			bajando_a_cero = false;
		}

		//Drive (arcade con rampa)
		float dir_objetivo  = master.get_analog(ANALOG_LEFT_Y);
		float turn_objetivo = master.get_analog(ANALOG_RIGHT_X);

		//Más lento con el brazo alto
		if (lift_altura() > ALTURA_LENTO) {
			dir_objetivo  *= FACTOR_LENTO;
			turn_objetivo *= FACTOR_LENTO;
		}

		dir_actual  = rampa(dir_actual,  dir_objetivo,  RAMP_ACELERAR,      RAMP_FRENAR);
		turn_actual = rampa(turn_actual, turn_objetivo, RAMP_GIRO_ACELERAR, RAMP_GIRO_FRENAR);

		//Mezcla arcade (stick a la derecha = gira a la derecha)
		float izq_f = dir_actual + turn_actual;
		float der_f = dir_actual - turn_actual;

		//Si alguno pasa de 127, reduce los dos igual para no perder la curva
		float maximo = fmaxf(fabsf(izq_f), fabsf(der_f));
		if (maximo > 127.0f) {
			izq_f *= 127.0f / maximo;
			der_f *= 127.0f / maximo;
		}

		drive_izq.move(limitar127((int)roundf(izq_f)));
		drive_der.move(limitar127((int)roundf(der_f)));

		//Control: H = altura, N = nivel, T = temperatura (cada 60 ms)
		if (++ciclo_ctrl >= 3) {
			ciclo_ctrl = 0;
			master.print(0, 0, "H%-5.0f N%d T%2.0f   ", lift_altura(), Cascade_value, lift_temp_max());
		}
		//Brain (cada 100 ms)
		if (++ciclo_lcd >= 5) {
			ciclo_lcd = 0;
			pros::lcd::print(3, "Alt:%.0f  Nivel:%d", lift_altura(), Cascade_value);
			pros::lcd::print(4, "M7:%.0f  M8:%.0f",
			                 cascade1.get_position(), cascade2.get_position());
			pros::lcd::print(5, "T M7:%.0f M8:%.0f",
			                 cascade1.get_temperature(), cascade2.get_temperature());
		}

		pros::delay(20);	//50 Hz
	}
}