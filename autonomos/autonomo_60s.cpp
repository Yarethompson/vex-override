#include "main.h" // Librerías de PROS
#include <cmath>
#include <vector>

//Drive: 4 motores verdes (2 por lado, en MotorGroup)
//Doble reversa (DR4B): 2 motores rojos, engrane 36 -> 84
//Garra: 1 motor rojo
//Toogle: 1 motor verde

//Drive
pros::MotorGroup drive_izq({-1, -4});	//izquierda: delantero 1, trasero 4
pros::MotorGroup drive_der({2, 3});		//derecha: delantero 2, trasero 3

//Doble reversa (DR4B)
pros::Motor motor_doble_reversa_derecho(7);		//lado derecho
pros::Motor motor_doble_reversa_izquierdo(8);	//lado izquierdo
pros::Motor garra(5);
pros::Motor motor_toogle({-6});	//motor toogle (verde). Cambia el puerto si lo conectaste en otro

//Sentido de giro de cada motor de la doble reversa
const int Sentido_doble_reversa_derecha   = -1;
const int Sentido_doble_reversa_izquierda =  1;

//Velocidades de la doble reversa (RPM, rojo máx. 100)
const int Velocidad_subir_doble_reversa = 75;
const int Velocidad_bajar_doble_reversa = 60;

//Alturas de cada nivel (counts del motor)
//Nivel:                                    0    1    2    3
const int alturas_bases_negras[] = {0, 1310, 2010, 2700};	//teleop: bases negras
const int alturas_goals_chicos[] = {0, 480, 1075, 1350};	//autónomo: goals chicos azul/rojo
const int Nivel_maximo    = 3;
const int Cantidad_niveles = Nivel_maximo + 1;

//Drive más lento con la doble reversa alta
const double Altura_para_reducir_velocidad = 1600;	//counts
const float  Factor_velocidad_reducida     = 0.6f;	//60 %

//Garra
//Se mueve con VELOCIDAD (RPM, lazo cerrado): no depende de la carga de la batería
const int GARRA_VEL_CERRAR = 100;	//RPM para cerrar (rojo máx. 100)
const int GARRA_VEL_ABRIR  = -90;	//RPM para abrir (negativo). Abre contra las ligas
//Cuando llega al tope, baja a una potencia de SOSTENER para no calentar el motor
const int GARRA_SOSTENER_CERRADA = 25;	//potencia (voltaje) para apretar el goal. Las ligas ayudan
const int GARRA_SOSTENER_ABIERTA = -40;	//potencia para que las ligas no la cierren. Si se cierra sola, subir a -50
const uint32_t Garra_tiempo_minimo = 120;	//ms antes de revisar si ya se detuvo (tiempo para arrancar)
const uint32_t Garra_tiempo_maximo = 700;	//ms máximo moviéndose rápido (por si nunca detecta el tope)
const double   Garra_vel_detenida  = 5;		//RPM: por debajo de esto se considera que llegó al tope

volatile bool garra_en_movimiento = false;		//true mientras va rápido hacia el tope
volatile uint32_t garra_momento_inicio = 0;
pros::Mutex candado_garra;
void actualizar_garra();						//(se define más abajo)

//Toogle
const int      Potencia_activar_toogle    = 127;	//potencia al ACTIVAR (máxima, 127)
const uint32_t Tiempo_activar_toogle      = 400;	//ms que gira al ACTIVAR
const int      Potencia_desactivar_toogle = 127;	//magnitud al DESACTIVAR: el código la aplica NEGATIVA (-127)
const uint32_t Tiempo_desactivar_toogle   = 400;	//ms que gira al DESACTIVAR
const uint32_t Espera_para_subir_doble_reversa = 400;	//ms desde que empieza a desactivar hasta que la doble reversa ya puede subir

bool toogle_activado = false;					//estado actual (empieza desactivado)
volatile bool toogle_en_movimiento = false;		//true mientras está girando
volatile uint32_t toogle_momento_fin = 0;		//momento en que debe apagarse
volatile uint32_t toogle_momento_inicio = 0;	//momento en que empezó a girar

//Seguridad con la doble reversa
const double Altura_maxima_para_activar_toogle = 20;	//counts: si la doble reversa pasa de esta altura, el toogle se
														//regresa a DESACTIVADO solo y no se deja ACTIVAR
const bool Toogle_automatico_en_teleop = false;	//false = en teleop el toogle SOLO se mueve con R2 (y A lo cierra antes de subir). Arranca cerrado
														//true  = se abre solo con la doble reversa abajo 0.5 s
const uint32_t Espera_abajo_para_activar_toogle = 500;	//ms con la doble reversa abajo antes de que el toogle se active solo
pros::Mutex candado_toogle;								//evita que dos tareas cambien el toogle al mismo tiempo
double altura_doble_reversa();							//(se define más abajo)
volatile bool seguridad_toogle_activa = true;			//true = regreso automático y bloqueo con la doble reversa arriba (teleop)
														//el autónomo la apaga mientras corre

//Activa (true = potencia positiva) o desactiva (false = potencia negativa)
//Devuelve true si aceptó el cambio. No hace nada (y devuelve false) si:
//  - ya está en ese estado
//  - todavía está girando
//  - quieres ACTIVAR y la doble reversa no está abajo (desactivar siempre se permite)
bool cambiar_estado_toogle(bool activar) {
	candado_toogle.take();
	bool aceptado = !(toogle_en_movimiento || activar == toogle_activado ||
	                  (activar && seguridad_toogle_activa &&
	                   altura_doble_reversa() > Altura_maxima_para_activar_toogle));
	if (aceptado) {
		toogle_activado = activar;
		motor_toogle.move(activar ? Potencia_activar_toogle : -Potencia_desactivar_toogle);
		toogle_momento_inicio = pros::millis();
		toogle_momento_fin = toogle_momento_inicio +
		                     (activar ? Tiempo_activar_toogle : Tiempo_desactivar_toogle);
		toogle_en_movimiento = true;
	}
	candado_toogle.give();
	return aceptado;
}

//Apaga el motor cuando termina su tiempo (400 ms)
void apagar_toogle_al_terminar() {
	if (toogle_en_movimiento && (int32_t)(pros::millis() - toogle_momento_fin) >= 0) {
		motor_toogle.move(0);
		toogle_en_movimiento = false;
	}
}

//Corta la activación en curso y regresa el toogle de inmediato (potencia máxima negativa)
//Solo regresa lo que ya avanzó: tiempo de regreso = tiempo transcurrido * potencia de activar / potencia de desactivar
//Devuelve true si estaba activándose y lo cortó
bool regresar_toogle_de_inmediato() {
	candado_toogle.take();
	bool se_estaba_activando = toogle_activado && toogle_en_movimiento;
	if (se_estaba_activando) {
		uint32_t ahora = pros::millis();
		uint32_t tiempo_transcurrido = ahora - toogle_momento_inicio;
		if (tiempo_transcurrido > Tiempo_activar_toogle) tiempo_transcurrido = Tiempo_activar_toogle;
		uint32_t tiempo_regreso = tiempo_transcurrido * Potencia_activar_toogle / Potencia_desactivar_toogle;
		toogle_activado = false;
		motor_toogle.move(-Potencia_desactivar_toogle);
		toogle_momento_inicio = ahora;
		toogle_momento_fin = ahora + tiempo_regreso;
	}
	candado_toogle.give();
	return se_estaba_activando;
}

//Lleva el toogle a su posición de reposo (DESACTIVADO) empujando suave contra el tope.
//Sirve para que siempre arranque donde el programa cree que está, aunque haya quedado fuera de lugar.
//No bloquea: la tarea de fondo lo apaga al terminar el tiempo.
const int      Potencia_reposo_toogle = 60;	//potencia suave hacia reposo (se aplica NEGATIVA)
const uint32_t Tiempo_reposo_toogle   = 300;	//ms empujando hacia reposo
void toogle_a_reposo() {
	candado_toogle.take();
	toogle_activado = false;
	motor_toogle.move(-Potencia_reposo_toogle);
	toogle_momento_inicio = pros::millis();
	toogle_momento_fin = toogle_momento_inicio + Tiempo_reposo_toogle;
	toogle_en_movimiento = true;
	candado_toogle.give();
}

//Si la doble reversa sube y el toogle está activado, lo regresa a desactivado (400 ms)
//Si todavía está girando, espera a que termine y luego lo regresa
void vigilar_toogle_con_doble_reversa() {
	if (seguridad_toogle_activa && toogle_activado && !toogle_en_movimiento &&
	    altura_doble_reversa() > Altura_maxima_para_activar_toogle) {
		cambiar_estado_toogle(false);
	}
}

//Tarea en segundo plano (revisa cada 10 ms)
void funcion_tarea_toogle(void*) {
	while (true) {
		apagar_toogle_al_terminar();
		vigilar_toogle_con_doble_reversa();
		actualizar_garra();
		pros::delay(10);
	}
}
pros::Task* tarea_toogle = nullptr;

//Funciones de la doble reversa

//Modo de freno de los 2 motores
void modo_freno_doble_reversa(pros::motor_brake_mode_e_t modo) {
	motor_doble_reversa_derecho.set_brake_mode(modo);
	motor_doble_reversa_izquierdo.set_brake_mode(modo);
}

//Mueve la doble reversa a una altura (positivo = arriba)
void mover_doble_reversa_a_altura(double altura, int velocidad) {
	modo_freno_doble_reversa(pros::E_MOTOR_BRAKE_HOLD);
	motor_doble_reversa_derecho.move_absolute(Sentido_doble_reversa_derecha * altura, velocidad);
	motor_doble_reversa_izquierdo.move_absolute(Sentido_doble_reversa_izquierda * altura, velocidad);
}

//Suelta la doble reversa abajo para que no gaste corriente
void soltar_doble_reversa() {
	modo_freno_doble_reversa(pros::E_MOTOR_BRAKE_COAST);
	motor_doble_reversa_derecho.brake();
	motor_doble_reversa_izquierdo.brake();
}

//Altura actual (promedio de los 2 motores)
double altura_doble_reversa() {
	return (Sentido_doble_reversa_derecha * motor_doble_reversa_derecho.get_position() +
	        Sentido_doble_reversa_izquierda * motor_doble_reversa_izquierdo.get_position()) / 2.0;
}

//Temperatura del motor más caliente
double temperatura_maxima_doble_reversa() {
	return fmax(motor_doble_reversa_derecho.get_temperature(),
	            motor_doble_reversa_izquierdo.get_temperature());
}

//Nivel más cercano a una altura
int nivel_doble_reversa_mas_cercano(double altura) {
	int mejor_nivel = 0;
	for (int nivel = 1; nivel < Cantidad_niveles; nivel++) {
		if (fabs(altura - alturas_bases_negras[nivel]) <
		    fabs(altura - alturas_bases_negras[mejor_nivel])) mejor_nivel = nivel;
	}
	return mejor_nivel;
}

//Funciones generales

//true si el motor ya llegó
bool motor_llego_a_objetivo(pros::Motor& motor, double tolerancia = 10) {
	return fabs(motor.get_position() - motor.get_target_position()) <= tolerancia;
}

//true si todo el grupo ya llegó
bool grupo_llego_a_objetivo(pros::MotorGroup& grupo, double tolerancia = 10) {
	std::vector<double> posiciones = grupo.get_position_all();
	std::vector<double> objetivos  = grupo.get_target_position_all();
	for (size_t i = 0; i < posiciones.size() && i < objetivos.size(); i++) {
		if (fabs(posiciones[i] - objetivos[i]) > tolerancia) return false;
	}
	return true;
}

//Estado de la garra: empieza CERRADA porque las ligas la cierran
bool garra_cerrada = true;

//Abre o cierra la garra (no bloquea: la tarea de fondo detecta el tope y baja a "sostener")
void garra_set(bool cerrar) {
	candado_garra.take();
	garra_cerrada = cerrar;					//recordar cómo quedó
	garra.move_velocity(cerrar ? GARRA_VEL_CERRAR : GARRA_VEL_ABRIR);
	garra_momento_inicio = pros::millis();
	garra_en_movimiento = true;
	candado_garra.give();
}

//Tarea de fondo (cada 10 ms): cuando la garra se detiene en el tope, cambia a potencia de sostener
void actualizar_garra() {
	candado_garra.take();
	if (garra_en_movimiento) {
		uint32_t t = pros::millis() - garra_momento_inicio;
		bool llego_al_tope = t >= Garra_tiempo_minimo &&
		                     fabs(garra.get_actual_velocity()) < Garra_vel_detenida;
		if (llego_al_tope || t >= Garra_tiempo_maximo) {
			garra.move(garra_cerrada ? GARRA_SOSTENER_CERRADA : GARRA_SOSTENER_ABIERTA);
			garra_en_movimiento = false;
		}
	}
	candado_garra.give();
}

//LCD
void on_center_button() {
	static bool presionado = false;
	presionado = !presionado;
	if (presionado) pros::lcd::set_text(2, "I was pressed!");
	else            pros::lcd::clear_line(2);
}

//Initialize: configura y pone en 0 al encender (doble reversa abajo, garra cerrada por las ligas)
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello ZERO-OHMS!");
	pros::lcd::register_btn1_cb(on_center_button);

	//Drive: verde
	for (pros::MotorGroup* grupo : {&drive_izq, &drive_der}) {
		grupo->set_gearing_all(pros::E_MOTOR_GEAR_GREEN);
		grupo->set_encoder_units_all(pros::E_MOTOR_ENCODER_COUNTS);
		grupo->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
		grupo->tare_position_all();
	}

	//Doble reversa: rojo
	for (pros::Motor* motor : {&motor_doble_reversa_derecho, &motor_doble_reversa_izquierdo}) {
		motor->set_gearing(pros::E_MOTOR_GEAR_RED);
		motor->set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
		motor->set_brake_mode(pros::E_MOTOR_BRAKE_COAST);	//descansa abajo
		motor->tare_position();
	}

	//Garra: rojo
	garra.set_gearing(pros::E_MOTOR_GEAR_RED);
	garra.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	garra.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	garra.set_current_limit(2500);	//límite normal del motor: toda la fuerza al moverse (ya no se calienta sosteniendo)
	garra.tare_position();

	//Toogle: verde
	motor_toogle.set_gearing(pros::E_MOTOR_GEAR_GREEN);
	motor_toogle.set_encoder_units(pros::E_MOTOR_ENCODER_COUNTS);
	motor_toogle.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);	//se queda en su lugar al apagarse
	motor_toogle.tare_position();
	tarea_toogle = new pros::Task(funcion_tarea_toogle);	//apaga el motor al terminar su tiempo
}

void disabled() {}
void competition_initialize() {}

//Datos del robot para el autónomo
const double Diametro_rueda     = 4.0;			//pulgadas
const double Relacion_engranes  = 84.0 / 60.0;	//vueltas de rueda por vuelta de motor
												//(si sale al revés, poner 60.0 / 84.0)
const double Ancho_entre_ruedas = 12.2047;			//pulgadas: centro de rueda izq a centro de rueda der. MÍDELO

//Ajustes (empiezan en 1.0)
//Factor_correccion_distancia = lo que pediste / lo que avanzó de verdad
//Factor_correccion_giro      = lo que pediste / lo que giró de verdad
const double Factor_correccion_distancia = 1.0;
const double Factor_correccion_giro      = 1.0;

//Conversiones (no tocar)
const double Counts_por_pulgada = (900.0 / (M_PI * Diametro_rueda * Relacion_engranes)) * Factor_correccion_distancia;
const double Counts_por_grado   = (M_PI * Ancho_entre_ruedas / 360.0) * Counts_por_pulgada * Factor_correccion_giro;

//Autónomo
void autonomous() {
	//Tiempos máximos de espera (por si el robot se atora)
	const uint32_t Tiempo_limite_drive          = 2000;	//ms
	const uint32_t Tiempo_limite_doble_reversa  = 3000;	//ms

	seguridad_toogle_activa = false;	//en autónomo tú decides cuándo activar el toogle

	//El autónomo empieza con el toogle DESACTIVADO: lo manda a su lugar de reposo
	//(empujón suave de 300 ms en segundo plano, mientras el robot hace sus primeros movimientos)
	toogle_a_reposo();

	//Reiniciar encoders del chasis al empezar el autónomo
	drive_izq.tare_position_all();
	drive_der.tare_position_all();
	pros::delay(20);	//da tiempo a que el tare se aplique

	uint32_t tiempo_inicio_autonomo = pros::millis();

	//Espera hasta que "condicion_cumplida()" sea true o se acabe el tiempo
	auto esperar = [&](auto condicion_cumplida, uint32_t tiempo_limite_ms) {
		uint32_t inicio = pros::millis();
		while (pros::millis() - inicio < tiempo_limite_ms) {
			if (condicion_cumplida()) break;
			pros::delay(10);
		}
	};

	//Mover: cada lado lo que le digas en counts (izquierda, derecha, velocidad, pausa)
	auto mover_lados = [&](double counts_izquierda, double counts_derecha, int velocidad, int pausa_ms = 50) {
		drive_izq.move_relative(counts_izquierda, velocidad);
		drive_der.move_relative(counts_derecha, velocidad);
		//Tiempo límite según la distancia: lo que debería tardar + 500 ms (máximo 2 s)
		double counts_maximos = fmax(fabs(counts_izquierda), fabs(counts_derecha));
		uint32_t tiempo_limite = (uint32_t)(counts_maximos / (velocidad * 15.0) * 1000.0) + 500;
		if (tiempo_limite > Tiempo_limite_drive) tiempo_limite = Tiempo_limite_drive;
		esperar([&] { return grupo_llego_a_objetivo(drive_izq) &&
		                     grupo_llego_a_objetivo(drive_der); },
		        tiempo_limite);
		pros::delay(pausa_ms);	//que se asiente
	};

	//Atajos en counts
	auto avanzar = [&](double counts, int velocidad, int pausa_ms = 50) {
		mover_lados(counts, counts, velocidad, pausa_ms);	//(-) retrocede
	};
	auto girar = [&](double counts, int velocidad, int pausa_ms = 50) {
		mover_lados(counts, -counts, velocidad, pausa_ms);	//(-) gira al otro lado
	};

	//Los que vas a usar
	//Pulgadas: (+) avanza, (-) retrocede
	auto avanzar_pulgadas = [&](double pulgadas, int velocidad, int pausa_ms = 50) {
		avanzar(pulgadas * Counts_por_pulgada, velocidad, pausa_ms);
	};
	//Grados: (+) derecha, (-) izquierda
	auto girar_grados = [&](double grados, int velocidad, int pausa_ms = 150) {
		girar(grados * Counts_por_grado, velocidad, pausa_ms);
	};

	//Doble reversa a un nivel, sube o baja (esperar_llegada = false para que siga el código)
	auto mover_doble_reversa = [&](int nivel, int velocidad, bool esperar_llegada = true) {
		mover_doble_reversa_a_altura(alturas_bases_negras[nivel], velocidad);
		if (!esperar_llegada) return;
		esperar([&] { return motor_llego_a_objetivo(motor_doble_reversa_derecho, 20) &&
		                     motor_llego_a_objetivo(motor_doble_reversa_izquierdo, 20); },
		        Tiempo_limite_doble_reversa);
		if (nivel == 0) soltar_doble_reversa();
	};

	//Garra: cierra (true) o abre (false) y espera a que llegue al tope (máx. Garra_tiempo_maximo)
	auto mover_garra = [&](bool cerrar, int pausa_ms = 0) {
		garra_set(cerrar);
		esperar([&] { return !garra_en_movimiento; }, Garra_tiempo_maximo + 50);
		if (pausa_ms > 0) pros::delay(pausa_ms);
	};

	//Toogle: activa (true) o desactiva (false)
	auto mover_toogle = [&](bool activar, bool esperar_termino = true) {
		esperar([&] { return !toogle_en_movimiento; }, Tiempo_activar_toogle + 500);
		if (activar) {
			esperar([&] { return altura_doble_reversa() < Altura_maxima_para_activar_toogle; }, 1500);
		}
		if (!cambiar_estado_toogle(activar)) return;	//ya estaba así: no espera
		if (!esperar_termino) return;
		esperar([&] { return !toogle_en_movimiento; }, Tiempo_activar_toogle + 500);
	};

	//Evita avisos por lambdas que aún no se usan
	(void)avanzar; (void)girar; (void)avanzar_pulgadas; (void)girar_grados;
	(void)mover_doble_reversa; (void)mover_garra; (void)mover_toogle;

    //Skills 60s Autonomo
    //IMPORTANTE: el robot arranca en el MISMO lugar que el autónomo DERECHO.

	auto pegar_a_pared = [&](int potencia, uint32_t tiempo_ms) {
		drive_izq.move(potencia);
		drive_der.move(potencia);
		pros::delay(tiempo_ms);
		drive_izq.move(0);
		drive_der.move(0);
		pros::delay(100);	//que se asiente
	};
    (void)pegar_a_pared;
	auto tiempo_ms = [&]() { return (unsigned long)(pros::millis() - tiempo_inicio_autonomo); };

	//BLOQUE 1: GOAL DERECHO 
	mover_garra(true);
	avanzar_pulgadas(7.65, 65);
	mover_doble_reversa(1, Velocidad_subir_doble_reversa, false);
	girar_grados(74, 40);
	avanzar_pulgadas(9.1, 47, 100);
	mover_garra(false);
	avanzar_pulgadas(-10.25, 60);
	girar_grados(-60,100);
	mover_doble_reversa(0, Velocidad_bajar_doble_reversa);
	avanzar_pulgadas(15, 80);
	girar_grados(29, 100);
	avanzar_pulgadas(13.5, 65);
	mover_garra(true);
	mover_doble_reversa(2, Velocidad_subir_doble_reversa, true);
	avanzar_pulgadas(-12.55, 70);
	girar_grados(-28, 100);
	avanzar_pulgadas(-15, 80);
	girar_grados(51.5,100);
	avanzar_pulgadas(8.5, 60);
	mover_garra(false);
	avanzar_pulgadas(-9,100);
	mover_doble_reversa(0, Velocidad_bajar_doble_reversa,true);
	girar_grados(-55, 130);
	mover_toogle(true, true);
	avanzar_pulgadas(-4,100);
	avanzar_pulgadas(4,100);
	avanzar_pulgadas(-4,100);
	avanzar_pulgadas(4,100);
	mover_toogle(false);
	unsigned long t1 = tiempo_ms();

	//BLOQUE 2: TRASLADO al punto de inicio del IZQUIERDO
	girar_grados(0, 80);		//AJUSTAR
	avanzar_pulgadas(0, 90);	//AJUSTAR
	girar_grados(0, 80);		//AJUSTAR
	//pegar_a_pared(-60, 600);	//AJUSTAR
    unsigned long t2 = tiempo_ms();

	// BLOQUE 3: GOAL IZQUIERDO
	mover_garra(true);
	avanzar_pulgadas(7.6, 65);
	mover_doble_reversa(1, Velocidad_subir_doble_reversa, false);
	girar_grados(-77, 40);
	avanzar_pulgadas(9.15, 45, 100);
	mover_garra(false);
	avanzar_pulgadas(-10.25, 60);
	girar_grados(60,100);
	mover_doble_reversa(0, Velocidad_bajar_doble_reversa);
	avanzar_pulgadas(15, 80);
	girar_grados(-39,55);
	avanzar_pulgadas(13.1,75);
	mover_garra(true);
	mover_doble_reversa(2, Velocidad_subir_doble_reversa);
	avanzar_pulgadas(-13.5,75);
	girar_grados(-69,75);
	avanzar_pulgadas(7.5,60);
	mover_garra(false);
	avanzar_pulgadas(-10.5,80);
	girar_grados(123,75);
	mover_doble_reversa(0, Velocidad_bajar_doble_reversa);
	mover_toogle(true, true);
	avanzar_pulgadas(-23,80);
	avanzar_pulgadas(10,80);
	avanzar_pulgadas(-10,80);
	avanzar_pulgadas(10,80);
	mover_toogle(false);
	unsigned long t3 = tiempo_ms();

	//Tiempos por bloque (ms desde que empezó): ver en el Brain
	pros::lcd::print(0, "B1:%lu B2:%lu B3:%lu", t1, t2, t3);
	//Tiempo que tardó (debe ser menor a 60000 ms en Skills)
	pros::lcd::print(6, "Auto: %lu ms", (unsigned long)(pros::millis() - tiempo_inicio_autonomo));

	seguridad_toogle_activa = true;	//vuelve la seguridad para teleop
}

//Rampa
const float Rampa_aceleracion_avance = 13.0f;
const float Rampa_frenado_avance     = 17.0f;
const float Rampa_aceleracion_giro   = 13.2f;
const float Rampa_frenado_giro       = 14.0f;

//Limita entre -127 y 127
int limitar_potencia(int potencia) {
	if (potencia > 127)  return 127;
	if (potencia < -127) return -127;
	return potencia;
}

//Suaviza el cambio de velocidad
float suavizar_velocidad(float velocidad_actual, float velocidad_objetivo, float paso_acelerar, float paso_frenar) {
	bool acelerando = (velocidad_objetivo * velocidad_actual >= 0) &&
	                  (fabsf(velocidad_objetivo) > fabsf(velocidad_actual));
	float paso = acelerando ? paso_acelerar : paso_frenar;
	if (velocidad_objetivo > velocidad_actual + paso) return velocidad_actual + paso;
	if (velocidad_objetivo < velocidad_actual - paso) return velocidad_actual - paso;
	return velocidad_objetivo;
}

//Teleop
//Stick izq Y = avanzar | Stick der X = girar
//A = sube nivel | B = baja nivel | L1 = hasta abajo | R1 = garra | R2 = toogle (abre/cierra)
//(A, B, L1, R1 y R2 son del control secundario)
//Toogle automático: doble reversa abajo 0.5 s, se activa solo (una vez por bajada)
//Al subir la doble reversa (A): el toogle se desactiva (400 ms, potencia máxima)
//Abajo + Derecha (control principal) = correr el autónomo para probarlo
void opcontrol() {
	pros::Controller control_principal(pros::E_CONTROLLER_MASTER);
	pros::Controller control_secundario(pros::E_CONTROLLER_PARTNER);

	seguridad_toogle_activa = true;	//por si el campo cortó el autónomo antes de que terminara
	toogle_a_reposo();				//por si el toogle quedó activado o fuera de lugar

	bool GARRA = garra_cerrada;	//cómo quedó la garra (al prender: cerrada por las ligas)
	float avance_actual = 0;
	float giro_actual   = 0;

	int nivel_actual = nivel_doble_reversa_mas_cercano(altura_doble_reversa());	//nivel inicial

	int  nivel_pendiente_por_subir = -1;		//nivel al que el driver quiere subir (-1 = ninguno)
	bool doble_reversa_abajo = false;			//true mientras la doble reversa está en la posición 0
	uint32_t momento_llegada_abajo = 0;			//momento en que llegó abajo (ms)
	bool toogle_activado_automaticamente = false;	//ya activó el toogle solo en esta bajada
	bool bajando_a_nivel_cero = false;			//true cuando va al nivel 0
	int ciclos_pantalla_control = 0;
	int ciclos_pantalla_brain   = 0;

	while (true) {
		//Probar el autónomo (Abajo + Derecha)
		if (control_principal.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN) &&
		    control_principal.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
			autonomous();
			//Al regresar, el estado de la doble reversa y la garra pudo cambiar
			nivel_actual = nivel_doble_reversa_mas_cercano(altura_doble_reversa());
			GARRA = garra_cerrada;	//cómo dejó la garra el autónomo
			bajando_a_nivel_cero = false;
			nivel_pendiente_por_subir = -1;
			doble_reversa_abajo = false;
			toogle_activado_automaticamente = false;
			avance_actual = 0;
			giro_actual = 0;
		}

		//Garra (R1)
		if (control_secundario.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
			GARRA = !GARRA;
			garra_set(GARRA);
		}

        //Toogle (R2)
		if (control_secundario.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
			if (!toogle_en_movimiento){
			cambiar_estado_toogle(!toogle_activado);
			toogle_activado_automaticamente = true;
			}
		}

		//A: sube un nivel
		if (control_secundario.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
			if (nivel_actual < Nivel_maximo) {
				nivel_actual += 1;
				nivel_pendiente_por_subir = nivel_actual;	//sube cuando el toogle ya esté desactivado
				bajando_a_nivel_cero = false;
			}
		}
		//B: baja un nivel
		else if (control_secundario.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
			if (nivel_actual > 0) {
				nivel_actual -= 1;
				if (nivel_pendiente_por_subir >= 0) {	//aún esperando al toogle: solo ajusta el objetivo
					nivel_pendiente_por_subir = (nivel_actual > 0) ? nivel_actual : -1;
				} else {
					mover_doble_reversa_a_altura(alturas_bases_negras[nivel_actual],
					                             Velocidad_bajar_doble_reversa);
				}
				bajando_a_nivel_cero = (nivel_actual == 0);
			}
		}
		//L1: hasta abajo
		else if (control_secundario.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			nivel_actual = 0;
			nivel_pendiente_por_subir = -1;
			mover_doble_reversa_a_altura(alturas_bases_negras[0], Velocidad_bajar_doble_reversa);
			bajando_a_nivel_cero = true;
		}

		//Ya abajo: soltar la doble reversa
		if (bajando_a_nivel_cero && altura_doble_reversa() < 15) {
			soltar_doble_reversa();
			bajando_a_nivel_cero = false;
		}

		//Subida pendiente: primero se desactiva el toogle y luego sube la doble reversa
		if (nivel_pendiente_por_subir >= 0) {
			if (toogle_activado && toogle_en_movimiento) {
				regresar_toogle_de_inmediato();	//se estaba activando: corta y lo regresa de inmediato
			} else if (toogle_activado) {
				cambiar_estado_toogle(false);	//empieza a desactivar (potencia máxima, 400 ms, en segundo plano)
			} else if (!toogle_en_movimiento ||
			           pros::millis() - toogle_momento_inicio >= Espera_para_subir_doble_reversa) {
				//ya pasaron 400 ms desde que empezó a desactivar (el toogle termina solo): sube
				mover_doble_reversa_a_altura(alturas_bases_negras[nivel_pendiente_por_subir],
				                             Velocidad_subir_doble_reversa);
				nivel_pendiente_por_subir = -1;
			}
		}

		//Toogle automático: doble reversa abajo 0.5 s -> se activa (una sola vez por bajada)
		bool doble_reversa_esta_abajo_ahora = (altura_doble_reversa() < Altura_maxima_para_activar_toogle) &&
		                                      (nivel_actual == 0) && (nivel_pendiente_por_subir < 0);
		if (Toogle_automatico_en_teleop && doble_reversa_esta_abajo_ahora) {
			if (!doble_reversa_abajo) {
				doble_reversa_abajo = true;
				momento_llegada_abajo = pros::millis();
			}
			if (!toogle_activado_automaticamente &&
			    pros::millis() - momento_llegada_abajo >= Espera_abajo_para_activar_toogle) {
				//si ya está activado cuenta como hecho; si aún gira, reintenta en el siguiente ciclo
				if (toogle_activado || cambiar_estado_toogle(true)) toogle_activado_automaticamente = true;
			}
		} else {
			doble_reversa_abajo = false;
			toogle_activado_automaticamente = false;	//cuando la doble reversa vuelva a bajar, se activa otra vez
		}

		//Drive (arcade con rampa)
		float avance_objetivo = control_principal.get_analog(ANALOG_LEFT_Y);
		float giro_objetivo   = control_principal.get_analog(ANALOG_RIGHT_X);

		//Más lento con la doble reversa alta
		if (altura_doble_reversa() > Altura_para_reducir_velocidad) {
			avance_objetivo *= Factor_velocidad_reducida;
			giro_objetivo   *= Factor_velocidad_reducida;
		}

		avance_actual = suavizar_velocidad(avance_actual, avance_objetivo,
		                                   Rampa_aceleracion_avance, Rampa_frenado_avance);
		giro_actual   = suavizar_velocidad(giro_actual, giro_objetivo,
		                                   Rampa_aceleracion_giro, Rampa_frenado_giro);

		//Mezcla arcade (stick a la derecha = gira a la derecha)
		float potencia_izquierda = avance_actual + giro_actual;
		float potencia_derecha   = avance_actual - giro_actual;

		//Si alguno pasa de 127, reduce los dos igual para no perder la curva
		float potencia_maxima = fmaxf(fabsf(potencia_izquierda), fabsf(potencia_derecha));
		if (potencia_maxima > 127.0f) {
			potencia_izquierda *= 127.0f / potencia_maxima;
			potencia_derecha   *= 127.0f / potencia_maxima;
		}

		drive_izq.move(limitar_potencia((int)roundf(potencia_izquierda)));
		drive_der.move(limitar_potencia((int)roundf(potencia_derecha)));

		//Control: H = altura, N = nivel, T = temperatura (cada 60 ms)
		if (++ciclos_pantalla_control >= 3) {
			ciclos_pantalla_control = 0;
			control_principal.print(0, 0, "H%-5.0f N%d T%2.0f   ",
			                       altura_doble_reversa(), nivel_actual, temperatura_maxima_doble_reversa());
		}
		//Brain (cada 100 ms)
		if (++ciclos_pantalla_brain >= 5) {
			ciclos_pantalla_brain = 0;
			pros::lcd::print(3, "Alt:%.0f  Nivel:%d", altura_doble_reversa(), nivel_actual);
			pros::lcd::print(4, "M7:%.0f  M8:%.0f",
			                 motor_doble_reversa_derecho.get_position(),
			                 motor_doble_reversa_izquierdo.get_position());
			pros::lcd::print(5, "T M7:%.0f M8:%.0f Garra:%.0f",
			                 motor_doble_reversa_derecho.get_temperature(),
			                 motor_doble_reversa_izquierdo.get_temperature(),
			                 garra.get_temperature());
			pros::lcd::print(7, "Toogle: %s  enc:%.0f", toogle_activado ? "ACTIVADO" : "DESACTIVADO",
			                 motor_toogle.get_position());
		}

		pros::delay(20);	//50 Hz
	}
}