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

//.
//=====================================================================
//Define
#define SIZE_BUFF_RX 64
#define SIZE_BUFF_TX 64
#define ok_2_ms		 0
#define LED_HB	 5
#define togleHB		100
#define LED_Testigo 0
//#define builed
//#define LED_Testigo		
//.
//=====================================================================
//Prototipos
void InitUSART0();
void InitTMR0();
void InitPort();
void taskHeartbeat();
uint8_t uart_write(uint8_t b);
void onData(_sUNERBUSHandle *bus, uint8_t iStart);
void send_alive();
//.
//=====================================================================
// Variables globals 

_sUNERBUSHandle Bus;

uint8_t rxBuffer[SIZE_BUFF_RX];
uint8_t txBuffer[SIZE_BUFF_TX];

uint8_t countOnHB;				//variable para controlar el heartbeat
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
	DDRB|= (1<<LED_HB)|(1<<LED_Testigo);
	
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

uint8_t uart_write(uint8_t b) {
	while(!(UCSR0A & (1<<UDRE0)));
	UDR0 = b;
	return 1;
}

void onData(_sUNERBUSHandle *bus, uint8_t iStart) {
	//Cuando re recibe un paquete se llama esta funcion
	uint8_t cmd = bus->rx.buf[iStart - 1];

	switch(cmd) {
		case 0xF0: {
			uint8_t ack = UNERBUS_GetUInt8(bus);
			
			if(ack==0x0D){
				//prendemos una bandera(LED)
				PORTB |= _BV(LED_Testigo);
			}
			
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
	//init timer para conseguir ciclos
	
	Bus.rx.buf = rxBuffer;
    Bus.rx.maxIndexRingBuf = SIZE_BUFF_RX-1;

    Bus.tx.buf = txBuffer;
    Bus.tx.maxIndexRingBuf = SIZE_BUFF_TX-1;
   
	UNERBUS_Init(&Bus);
	
	Bus.WriteUSARTByte = uart_write;
	Bus.MyDataReady = onData;
	
	countOnHB = 0;
	uint8_t test_sent = 0;

	sei();
    while (1) 
    {
		if((GPIOR0 & _BV(ok_2_ms))){
			// --- ¡Pasaron 2 milisegundos! ---
			// 1. Limpiamos la bandera inmediatamente poniéndola en 0
			GPIOR0 &= ~_BV(ok_2_ms);			
			UNERBUS_Task(&Bus);
			// 2. Realizamos el control del heartbeat
			taskHeartbeat();
			//hace esto una sola vez
			if(!test_sent){
				send_alive();
				test_sent=1;
			}
				
	
		}
		
		
    }
}

