/*
 * protocoloUNER.c
 *
 * Created: 7/4/2026 03:59:02
 * Author : brian
 *
 * Stack de comunicacion: UNERBUS directo (sin capa Comm)
 * Clasificacion: FIFO propia con campo stage por caja
 * Actuadores:    Actuator de Luciano
 */
#define F_CPU	16000000u
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/common.h>
#include "UNERBUS.h"
#include "Actuator.h"

//=====================================================================
// typedef
//=====================================================================

/* MEF de startup: alive -> start -> configuracion */
typedef enum {
	TEST_IDLE,
	TEST_SEND_ALIVE,
	TEST_WAIT_ALIVE,
	TEST_SEND_START,
	TEST_WAIT_CONFIG,
	TEST_DONE
} test_state_t;

/* Contexto operativo del sistema */
typedef enum {
	SYS_IDLE,
	SYS_RUNNING,
	SYS_STOP,
	SYS_ERROR
} system_state_t;

/* Configuracion recibida del simulador al hacer START */
typedef struct {
	uint8_t velocidad;       // v*10
	uint8_t tipo_salida[3];  // salida 0,1,2 -> tipo de caja (6,8 o 10)
} config_t;

/*
 * Atributos de cada caja en transito.
 *
 * tipo:   tipo de caja (6, 8 o 10).
 * salida: actuador destino (0,1,2). No cambia durante el recorrido.
 * stage:  proximo sensor que debe detectar esta caja (0,1,2).
 *         Se inicializa en 0 al entrar a la cinta y avanza cada vez
 *         que la caja pasa por un sensor sin ser expulsada.
 */
typedef struct {
	uint8_t tipo;
	uint8_t salida;
	uint8_t stage;
} caja_t;

/* Lista de cajas en transito (mismo concepto que Classifier de Luciano) */
#define FIFO_SIZE 32
typedef struct {
	caja_t  buf[FIFO_SIZE];
	uint8_t head;
	uint8_t tail;
	uint8_t count;
} fifo_t;

//=====================================================================
// Defines
//=====================================================================
#define SIZE_BUFF_RX  64
#define SIZE_BUFF_TX  64
#define ok_2_ms       0
#define LED_HB        5
#define togleHB       100
#define LED_Testigo   0
#define LED_Testigo_1 1
#define BTN_ALIVE     PD5

// Comandos MICRO -> SIMU
#define CMD_ALIVE        0xF0
#define CMD_START        0x50
#define CMD_STOP         0x51
#define CMD_SET_ARM      0x52
#define CMD_RESET        0x53
#define CMD_SET_VELOCITY 0x54

// Eventos SIMU -> MICRO
#define CMD_IR_SENSOR    0x5E
#define CMD_NEW_BOX      0x5F

//=====================================================================
// Prototipos
//=====================================================================
void    InitUSART0(void);
void    InitTMR0(void);
void    InitPort(void);
void    taskHeartbeat(void);
void    taskButton(void);
uint8_t uart_write(uint8_t b);
void    onData(_sUNERBUSHandle *bus, uint8_t iStart);
void    taskControl(void);
void    procesarSensores(_sUNERBUSHandle *bus, uint8_t payload_len);
void    procesarSensor(uint8_t outNum);
void    FIFO_Init(fifo_t *f);
uint8_t FIFO_Push(fifo_t *f, caja_t *c);
uint8_t FIFO_Pop(fifo_t *f, caja_t *c);
void    FIFO_RemoveAt(fifo_t *f, uint8_t idx);
uint8_t getSalida(uint8_t tipo);
void    send_alive(void);
void    SetActuatorHW(uint8_t armNum, uint8_t state);
void    start_Up(void);
void    taskSystem(void);

//=====================================================================
// Variables globales
//=====================================================================
_sUNERBUSHandle Bus;

uint8_t rxBuffer[SIZE_BUFF_RX];
uint8_t txBuffer[SIZE_BUFF_TX];

uint8_t countOnHB = 0;

test_state_t   test_state = TEST_IDLE;
system_state_t cinta      = SYS_IDLE;

uint8_t flag_alive_ok  = 0;
uint8_t flag_config_ok = 0;
uint8_t flag_conect    = 0;

config_t cfg;

volatile uint8_t nueva_caja_flag = 0;
volatile uint8_t nueva_caja_tipo = 0;

fifo_t     fifo;
Actuator_t actuadores[3];

//=====================================================================
// ISR
//=====================================================================
ISR(TIMER0_COMPA_vect){
	OCR0A += 125;
	GPIOR0 |= _BV(ok_2_ms);
	UNERBUS_Timeout(&Bus);
}

ISR(USART_RX_vect){
	uint8_t byte = UDR0;
	UNERBUS_ReceiveByte(&Bus, byte);
}

//=====================================================================
// Inicializacion de perifericos
//=====================================================================
void InitTMR0(void){
	TCCR0A = 0;
	TIFR0  = TIFR0;
	OCR0A  = 124;
	TIMSK0 = (1 << OCIE0A);
	TCCR0B = (1 << CS02);
}

void InitUSART0(void){
	UBRR0  = 16;
	UCSR0A = (1 << U2X0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
	UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);
}

void InitPort(void){
	DDRB |=  (1 << LED_HB) | (1 << LED_Testigo) | (1 << LED_Testigo_1);
	DDRD &= ~(1 << BTN_ALIVE);
	PORTD |=  (1 << BTN_ALIVE);
}

//=====================================================================
// Heartbeat
//=====================================================================
void taskHeartbeat(void){
	if(countOnHB >= togleHB){
		PORTB ^= (1 << LED_HB);
		countOnHB = 0;
	} else {
		countOnHB++;
	}
}

//=====================================================================
// Boton (disponible para debug)
//=====================================================================
void taskButton(void){
	static uint8_t lastState = 1;
	static uint8_t debounce  = 0;
	uint8_t currentState = (PIND & (1 << BTN_ALIVE)) ? 1 : 0;
	if(currentState != lastState){
		debounce++;
		if(debounce > 5){
			if(lastState == 1 && currentState == 0) send_alive();
			lastState = currentState;
			debounce  = 0;
		}
	} else {
		debounce = 0;
	}
}

//=====================================================================
// MEF startup: alive -> start -> espera config
//=====================================================================
void start_Up(void){
	static uint16_t timer = 0;
	timer++;

	switch(test_state){

		case TEST_IDLE:
			test_state = TEST_SEND_ALIVE;
			break;

		case TEST_SEND_ALIVE:
			Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;
			UNERBUS_Send(&Bus, CMD_ALIVE, 0);
			flag_alive_ok = 0;
			test_state    = TEST_WAIT_ALIVE;
			timer         = 0;
			break;

		case TEST_WAIT_ALIVE:
			if(flag_alive_ok)      test_state = TEST_SEND_START;
			else if(timer > 1000)  test_state = TEST_SEND_ALIVE;
			break;

		case TEST_SEND_START:
			Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;
			UNERBUS_Send(&Bus, CMD_START, 0);
			flag_config_ok = 0;
			test_state     = TEST_WAIT_CONFIG;
			timer          = 0;
			break;

		case TEST_WAIT_CONFIG:
			if(flag_config_ok){
				test_state  = TEST_DONE;
				cinta       = SYS_RUNNING;
				flag_conect = 1;
				PORTB |= _BV(LED_Testigo_1);
			} else if(timer > 1000){
				test_state = TEST_SEND_START;
			}
			break;

		case TEST_DONE:
			break;
	}
}

//=====================================================================
// UART no bloqueante
//=====================================================================
uint8_t uart_write(uint8_t b){
	if(UCSR0A & (1 << UDRE0)){ UDR0 = b; return 1; }
	return 0;
}

//=====================================================================
// Callback de recepcion: despacha comandos del simulador
//=====================================================================
void onData(_sUNERBUSHandle *bus, uint8_t iStart){
	uint8_t data, data1;
	uint8_t cmd = UNERBUS_GetUInt8(bus);

	switch(cmd){

		case CMD_ALIVE:{
			data = UNERBUS_GetUInt8(bus);
			if(data == 0x0D){
				PORTB ^= (1 << LED_Testigo);
				flag_alive_ok = 1;
			}
			break;
		}

		case CMD_START:{
			cfg.velocidad      = UNERBUS_GetUInt8(bus);
			cfg.tipo_salida[0] = UNERBUS_GetUInt8(bus);
			cfg.tipo_salida[1] = UNERBUS_GetUInt8(bus);
			cfg.tipo_salida[2] = UNERBUS_GetUInt8(bus);
			flag_config_ok     = 1;
			break;
		}

		case CMD_STOP:{
			data = UNERBUS_GetUInt8(bus);
			if(data == 0x0D) cinta = SYS_STOP;
			break;
		}

		case CMD_SET_ARM:{
			data = UNERBUS_GetUInt8(bus);
			(void)data;
			break;
		}

		case CMD_RESET:{
			data = UNERBUS_GetUInt8(bus);
			if(data == 0x0D){
				cinta = SYS_IDLE;
				FIFO_Init(&fifo);
			} else if(data == 0x0A){
				cinta = SYS_ERROR;
			}
			break;
		}

		case CMD_SET_VELOCITY:{
			data  = UNERBUS_GetUInt8(bus);
			data1 = UNERBUS_GetUInt8(bus);
			if(data1 == 0x0D) cfg.velocidad = data;
			break;
		}

		case CMD_IR_SENSOR:{
			/*
			 * Payload variable: pares (outNum, irState)
			 * LENGTH esta 2 posiciones antes del CMD en el buffer
			 * LENGTH = 1(CMD) + N(payload) + 1(CKS)
			 */
			uint8_t lenPos      = (iStart - 2) & bus->rx.maxIndexRingBuf;
			uint8_t length      = bus->rx.buf[lenPos];
			uint8_t payload_len = length - 2;
			procesarSensores(bus, payload_len);
			break;
		}

		case CMD_NEW_BOX:{
			nueva_caja_tipo = UNERBUS_GetUInt8(bus);
			nueva_caja_flag = 1;
			break;
		}
	}
}

//=====================================================================
// Hardware: mover brazo via CMD_SET_ARM
//=====================================================================
void SetActuatorHW(uint8_t armNum, uint8_t state){
	uint8_t mask = (1 << armNum);
	uint8_t pos  = state ? mask : 0;
	Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;
	UNERBUS_WriteByte(&Bus, mask);
	UNERBUS_WriteByte(&Bus, pos);
	UNERBUS_Send(&Bus, CMD_SET_ARM, 2);
}

//=====================================================================
// FIFO
//=====================================================================
void FIFO_Init(fifo_t *f){
	f->head = f->tail = f->count = 0;
}

uint8_t FIFO_Push(fifo_t *f, caja_t *c){
	if(f->count >= FIFO_SIZE) return 0;
	f->buf[f->head] = *c;
	f->head = (f->head + 1) % FIFO_SIZE;
	f->count++;
	return 1;
}

uint8_t FIFO_Pop(fifo_t *f, caja_t *c){
	if(f->count == 0) return 0;
	*c = f->buf[f->tail];
	f->tail = (f->tail + 1) % FIFO_SIZE;
	f->count--;
	return 1;
}

/*
 * Elimina la caja en posicion idx (relativa al tail) desplazando
 * las siguientes. Mantiene el orden de llegada.
 */
void FIFO_RemoveAt(fifo_t *f, uint8_t idx){
	for(uint8_t i = idx; i + 1 < f->count; i++){
		uint8_t cur  = (f->tail + i)     % FIFO_SIZE;
		uint8_t next = (f->tail + i + 1) % FIFO_SIZE;
		f->buf[cur]  = f->buf[next];
	}
	f->count--;
	f->head = (f->tail + f->count) % FIFO_SIZE;
}

//=====================================================================
// getSalida: retorna el indice de salida para un tipo de caja
//=====================================================================
uint8_t getSalida(uint8_t tipo){
	for(uint8_t i = 0; i < 3; i++){
		if(cfg.tipo_salida[i] == tipo) return i;
	}
	return 0xFF;   // tipo no encontrado
}

//=====================================================================
// procesarSensor: logica de stage para un sensor activado
//
// Busca la caja mas antigua cuyo stage == outNum:
//   - Si es su salida destino ? intentar disparar
//       ok  ? eliminar de la lista
//       fail (actuador ocupado) ? avanzar stage (pasa de largo)
//   - Si no es su salida ? avanzar stage hacia el proximo sensor
//   - Si stage supera 2 ? caja perdida, eliminar
//=====================================================================
void procesarSensor(uint8_t outNum){

	for(uint8_t i = 0; i < fifo.count; i++){

		uint8_t idx = (fifo.tail + i) % FIFO_SIZE;
		caja_t *c   = &fifo.buf[idx];

		/* Solo la caja que espera exactamente este sensor */
		if(c->stage != outNum) continue;

		if(c->salida == outNum){
			/* Salida correcta: calcular delay y disparar */
			float    vel_cms = (cfg.velocidad / 10.0f) * 100.0f;
			float    dist_cm = 15.0f;   // ajustar empiricamente
			uint16_t delayMs = (vel_cms > 0)
			                   ? (uint16_t)((dist_cm / vel_cms) * 1000.0f)
			                   : 0;
			actuadores[outNum].delayTicks = delayMs / 2;

			if(Actuator_Trigger(&actuadores[outNum])){
				/* Disparo aceptado: expulsar caja */
				FIFO_RemoveAt(&fifo, i);
			} else {
				/* Actuador ocupado: caja pasa de largo */
				c->stage++;
				if(c->stage >= 3) FIFO_RemoveAt(&fifo, i);
			}

		} else {
			/* No es su salida: avanzar al proximo sensor */
			c->stage++;
			if(c->stage >= 3) FIFO_RemoveAt(&fifo, i);
		}

		return;   // solo procesar una caja por sensor activado
	}
}

//=====================================================================
// procesarSensores: lee todos los pares del payload
// Delega en procesarSensor solo cuando irState == 1
// Sin deteccion de flancos — el simulador garantiza un evento
// por presencia de caja, igual que en la solucion de Luciano
//=====================================================================
void procesarSensores(_sUNERBUSHandle *bus, uint8_t payload_len){

	uint8_t pares = payload_len / 2;

	for(uint8_t i = 0; i < pares; i++){
		uint8_t outNum = UNERBUS_GetUInt8(bus);
		uint8_t state  = UNERBUS_GetUInt8(bus);

		if(outNum > 2) continue;

		if(state == 1){
			procesarSensor(outNum);
		}
	}
}

//=====================================================================
// taskControl: nueva caja + proceso de actuadores (cada 2ms)
//=====================================================================
void taskControl(void){

	/* 1. Nueva caja medida en la entrada */
	if(nueva_caja_flag){
		nueva_caja_flag = 0;

		caja_t c;
		c.tipo   = nueva_caja_tipo;
		c.salida = getSalida(c.tipo);
		c.stage  = 0;              // empieza esperando sensor 0

		if(c.salida != 0xFF){
			FIFO_Push(&fifo, &c);
		}
	}

	/* 2. Avanzar FSM de actuadores (timing critico: cada 2ms) */
	for(uint8_t i = 0; i < 3; i++){
		Actuator_Process(&actuadores[i]);
	}
}

//=====================================================================
// MEF principal del sistema
//=====================================================================
void taskSystem(void){
	switch(cinta){

		case SYS_IDLE:
			break;

		case SYS_RUNNING:
			taskControl();
			break;

		case SYS_STOP:
			/* Seguir procesando actuadores que ya estaban en curso */
			for(uint8_t i = 0; i < 3; i++) Actuator_Process(&actuadores[i]);
			break;

		case SYS_ERROR:
			break;
	}
}

//=====================================================================
// send_alive
//=====================================================================
void send_alive(void){
	Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;
	UNERBUS_Send(&Bus, CMD_ALIVE, 0);
}

//=====================================================================
// main
//=====================================================================
int main(void){
	cli();

	InitPort();
	InitUSART0();
	InitTMR0();

	/* Inicializar UNERBUS */
	Bus.rx.buf             = rxBuffer;
	Bus.rx.maxIndexRingBuf = SIZE_BUFF_RX - 1;
	Bus.tx.buf             = txBuffer;
	Bus.tx.maxIndexRingBuf = SIZE_BUFF_TX - 1;
	UNERBUS_Init(&Bus);
	Bus.WriteUSARTByte = uart_write;
	Bus.MyDataReady    = onData;

	/* Inicializar FIFO y actuadores */
	FIFO_Init(&fifo);
	Actuator_Init(&actuadores[0], 0, 0, SetActuatorHW);
	Actuator_Init(&actuadores[1], 1, 0, SetActuatorHW);
	Actuator_Init(&actuadores[2], 2, 0, SetActuatorHW);

	/* Inicializar estado */
	cinta      = SYS_IDLE;
	countOnHB  = 0;

	sei();

	while(1){

		/* TX/RX siempre corriendo */
		UNERBUS_Task(&Bus);

		if(GPIOR0 & _BV(ok_2_ms)){
			GPIOR0 &= ~_BV(ok_2_ms);

			taskHeartbeat();

			if(!flag_conect) start_Up();
			else             taskSystem();
		}
	}
}