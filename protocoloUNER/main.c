/*
 * protocoloUNER.c
 *
 * Created: 7/4/2026 03:59:02
 * Author : brian
 */ 
#define F_CPU	16000000u	
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/common.h>
#include "UNERBUS.h"
//=====================================================================
	//typedef
typedef enum{
	TEST_IDLE,
	TEST_SEND_ALIVE,
	TEST_WAIT_ALIVE,
	TEST_SEND_START,
	TEST_WAIT_CONFIG,
	TEST_DONE
}test_state_t;
//.
//=====================================================================
//Define
#define SIZE_BUFF_RX 64
#define SIZE_BUFF_TX 64
#define ok_2_ms		 0
#define LED_HB	 5
#define togleHB		100
#define LED_Testigo 0
#define LED_Testigo_1 1
#define BTN_ALIVE	PD5					
//.
//=====================================================================
//Prototipos
void InitUSART0();
void InitTMR0();
void InitPort();
void taskHeartbeat();
void taskButton();
uint8_t uart_write(uint8_t b);
void onData(_sUNERBUSHandle *bus, uint8_t iStart);
void send_alive();
void taskTest();
//.
//=====================================================================
// Variables globals 

_sUNERBUSHandle Bus;

uint8_t rxBuffer[SIZE_BUFF_RX];
uint8_t txBuffer[SIZE_BUFF_TX];

uint8_t countOnHB;				//variable para controlar el heartbeat

test_state_t test_state = TEST_IDLE;
uint8_t flag_alive_ok = 0;
uint8_t flag_config_ok = 0;

uint8_t vel;
uint8_t s0;
uint8_t s1;
uint8_t s2;
//. 
 //=====================================================================
//ISR

ISR(TIMER0_COMPA_vect){
	OCR0A+=125;
	GPIOR0 |= _BV(ok_2_ms); //usa el sbi de asembler pone en1
	UNERBUS_Timeout(&Bus);
}

ISR(USART_RX_vect){
	uint8_t byte = UDR0;
	UNERBUS_ReceiveByte(&Bus,byte);	
}
//.
//=====================================================================
//Funciones
//Usamos el timer0 como temporizador general. Timer de 2ms
void InitTMR0(){
	
	TCCR0A = 0;
	TIFR0  = TIFR0;
	OCR0A  = 124;
	//habilitamos la interrupcion 	
	TIMSK0 = (1<<OCIE0A);
	// Se configura el pre-escalador 256
	TCCR0B = (1<<CS02);
	
}

void InitUSART0(){
	
	// Configuramos 115200
	UBRR0=16; 
	// no funciona en modo normal por eso se activa ese bit
	UCSR0A = (1 << U2X0);
	//8 bits de datos, 1 bit de parada, Sin paridad
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
	
	// Como no hacemos polling se usan interrupciones
	// Habilitar el Receptor, el Transmisor y la Interrupción de Recepción
	UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);

}

void InitPort(){

	//Configuramos el led heartbeat y el testigo como salidas
	DDRB|= (1<<LED_HB)|(1<<LED_Testigo)|(1<<LED_Testigo_1);
	//Configuramos el pulsador
	DDRD &= ~(1<<BTN_ALIVE);
	//Configuramos el pull-up interno
	PORTD |= (1<<BTN_ALIVE);
	
	
}

void taskHeartbeat(){
	// Esta funcion se invoca cada 2ms
	//100*2ms=200ms
	
	if(countOnHB >= togleHB){
		PORTB ^= (1<<LED_HB);  // toggle
		countOnHB = 0;
	}
	else{
		countOnHB++;
	}

}

void taskButton(){

static uint8_t lastState = 1;
static uint8_t debounce = 0;

uint8_t currentState = (PIND & (1<<BTN_ALIVE)) ? 1 : 0;

if(currentState != lastState){
	debounce++;
	if(debounce > 5){ // ~10 ms
		if(lastState == 1 && currentState == 0){
			send_alive();
		}
		lastState = currentState;
		debounce = 0;
	}
	}else{
	debounce = 0;
}
}

void taskTest(){

	static uint16_t timer = 0;

	timer++;

	switch(test_state){

		case TEST_IDLE:
		test_state = TEST_SEND_ALIVE;
		break;

		case TEST_SEND_ALIVE:
		Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;  // anclar siempre para cmd sin payload
		UNERBUS_Send(&Bus, 0xF0, 0);
		flag_alive_ok = 0;
		test_state = TEST_WAIT_ALIVE;
		timer = 0;
		break;

		case TEST_WAIT_ALIVE:
		if(flag_alive_ok){
			test_state = TEST_SEND_START;
		}
		else if(timer > 1000){
			test_state = TEST_SEND_ALIVE;
		}
		break;

		case TEST_SEND_START:
		Bus.iiTXw = (Bus.tx.iWrite + 7) & Bus.tx.maxIndexRingBuf;
		UNERBUS_Send(&Bus, 0x50, 0);
		flag_config_ok = 0;
		test_state = TEST_WAIT_CONFIG;
		timer = 0;
		break;

		case TEST_WAIT_CONFIG:
		if(flag_config_ok){
			test_state = TEST_DONE;
		}
		else if(timer > 1000){
			test_state = TEST_SEND_START;
		}
		break;

		case TEST_DONE:
		//PORTB ^= (1<<LED_Testigo_1);
		PORTB |= _BV(LED_Testigo_1);
		break;
	}
}

uint8_t uart_write(uint8_t b) {
    if (UCSR0A & (1 << UDRE0)) {
	    UDR0 = b;
	    return 1;   // byte enviado
    }
    return 0;       // USART ocupado, UNERBUS_Task reintentará
}

void onData(_sUNERBUSHandle *bus, uint8_t iStart) {

	uint8_t cmd = UNERBUS_GetUInt8(bus);

	switch(cmd){

		case 0xF0: {
			uint8_t data = UNERBUS_GetUInt8(bus);

			if(data == 0x0D){
				PORTB |= _BV(LED_Testigo);
				flag_alive_ok = 1;
			}
			break;
		}

		case 0x50: {
			// config: vel + 3 salidas
			vel = UNERBUS_GetUInt8(bus);
			s0  = UNERBUS_GetUInt8(bus);
			s1  = UNERBUS_GetUInt8(bus);
			s2  = UNERBUS_GetUInt8(bus);

			flag_config_ok = 1;
			break;
		}
	}
}

void send_alive(){
    UNERBUS_Send(&Bus, 0xF0, 0);	
}


//.
//===================================================================== 
int main(void)
{
	cli();

	InitPort();
	InitUSART0();
	InitTMR0();

	Bus.rx.buf = rxBuffer;
	Bus.rx.maxIndexRingBuf = SIZE_BUFF_RX - 1;

	Bus.tx.buf = txBuffer;
	Bus.tx.maxIndexRingBuf = SIZE_BUFF_TX - 1;

	UNERBUS_Init(&Bus);

	Bus.WriteUSARTByte = uart_write;
	Bus.MyDataReady = onData;

	sei();

	uint16_t tiempo = 0;

	while (1){
		//  ESTO SIEMPRE CORRIENDO (CLAVE)
		UNERBUS_Task(&Bus);

		if (GPIOR0 & _BV(ok_2_ms)){
			GPIOR0 &= ~_BV(ok_2_ms);

			taskHeartbeat();
			
			taskTest();

		}
	}
}


