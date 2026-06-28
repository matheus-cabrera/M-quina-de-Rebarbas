/*
 * Maquina_Rebarbas.c
 *
 * Created: 03/04/2026 20:59:25
 * Author : Matheus Beirão Cabrera
 */ 

#include <avr/io.h>
#include <util/delay.h>
#include <string.h>
#include "LCD_4Bits.h"
#include <stdlib.h>
#define TAXA 9600

/*######################### Macros p/ bits ##########################*/
#define set_bit(reg,bit)   ((reg) |= (1<<(bit)))
#define clr_bit(reg,bit)   ((reg) &= ~(1<<(bit)))
#define get_bit(reg,bit)   (((reg) >> (bit)) & 1)
#define cpl_bit(reg,bit) (reg^=(1<<bit))
/*###################################################################*/

/*######################## Entradas e Saídas ########################*/
//PORTA B
#define SH_CP PB0
#define DS PB1
#define ST_CP PB2
#define ESTEIRA PB3
#define A0 PB4
#define A1 PB5
#define B0 PB6
#define B1 PB7
//PORTA C
#define SENSOR_P PC0
#define CMD_DIR_MOTOR PC1
#define CMD_CIL_A PC2
#define CMD_GARRA PC3
#define CMD_GIRO_MOTOR PC4
#define PRENSA PC5
//ADC6 PARADA DE EMERGENCIA
//ADC7 BOTAO ON/OFF
/*###################################################################*/

/*################### Variáveis e Estados Globais ###################*/
//Quantidade de peças
int pecas_a_fazer = 0;
int pecas_anterior = 0; //SERVE APENAS PARA AUXILIAR NA ATUALIZAÇÃO DO DISPLAY LCD
int pecasFeitas = 0;

//Estados
enum estados {OFF,HOME,MOVE_PARA_ESTEIRA,DESCE_PARA_PEGAR,PEGA_PECA,SOBE_COM_PECA,MOVE_PARA_PRENSA,DESCE_PECA,SOLTA_PECA,DESCE_PRENSA,SOBE_PRENSA,EMERGENCIA,SETUP};
enum estados _estado_Principal = SETUP; //ESTADO SETUP PARA AUXILIAR NA INICIALIZAÇÃO
enum estados _estadoAnterior = -1; //SERVE APENAS PARA AUXILIAR NA ATUALIZAÇÃO DO DISPLAY LCD
enum estado_auxiliar {EST_PARADA,EST_LIGADA};
enum estado_auxiliar _estado_Esteira = EST_PARADA; //SERVE APENAS PARA AUXILIAR NA ATUALIZAÇÃO DO DISPLAY LCD
enum estado_auxiliar _estadoAnterior_Esteira = EST_PARADA; //SERVE APENAS PARA AUXILIAR NA ATUALIZAÇÃO DO DISPLAY LCD

//Flags
int bracoMovido = 0; //0 - Braço sobre a prensa | 1 - Braço sobre a esteira
int pegaPeca = 0; //0 - Sem peça | 1 - Segurando a peça

//Timer 0
volatile cnt_timer0 = 0;
enum modo_timer0 {NORMAL,CTC};

//Comunicação Serial
int VELOC = ((F_CPU/(TAXA*(16.0)))-1);
volatile char dado_rx[3];
volatile int index_rx = 0;

//Conversão para 7-Segmentos 
int valor_null[8] = {0,1,0,0,0,0,0,0};
int valor_0[8] = {0,0,1,1,1,1,1,1};
int valor_1[8] = {0,0,0,0,0,1,1,0};
int valor_2[8] = {0,1,0,1,1,0,1,1};
int valor_3[8] = {0,1,0,0,1,1,1,1};
int valor_4[8] = {0,1,1,0,0,1,1,0};
int valor_5[8] = {0,1,1,0,1,1,0,1};
int valor_6[8] = {0,1,1,1,1,1,0,1};
int valor_7[8] = {0,0,0,0,0,1,1,1};
int valor_8[8] = {0,1,1,1,1,1,1,1};
int valor_9[8] = {0,1,1,0,0,1,1,1};
	
//ADC
enum btn_adc {PE,ON};
/*###################################################################*/

/*############################ Timer 0 ##############################*/
ConfigTimer(modo_timer0) //Seleciona o modo de operação do timer
{
	switch(modo_timer0)
	{
		case(NORMAL):
			TCCR0A = 0; //Modo normal
			TIMSK0 = (1<<TOIE0); //ISR por overflow
			TCCR0B = (1<<CS02); //Timer 0 Prescaler 256 - Ativa contagem
			break;
		case(CTC):
			TCCR0A = (1<<WGM01);//Modo CTC
			TIMSK0 = (1<<OCIE0A); //ISR por comp A
			OCR0A = 77; //100Hz 
			TCCR0B = (1<<CS02); //Timer 0 Prescaler 256 - Ativa contagem
	}
}

ISR(TIMER0_OVF_vect) //Conta 1s
{
	if (cnt_timer0++ >= 122) //T = 256 * 256/ 8MHz = 8,192ms -> 1s/8,192ms = 122,07
	{
		switch(_estado_Principal)
		{
			case(PEGA_PECA):
				pegaPeca = 1;
				break;
			case(SOLTA_PECA):
				pegaPeca = 0;
				break;
		}
		//USART_Transmit("Deu certo"); //DEBUG
		TCCR0B = 0; //Para contagem
		cnt_timer0 = 0;
	}
}

ISR(TIMER0_COMPA_vect) //Conta 100 pulsos a 100Hz
{
	cpl_bit(PORTC,CMD_GIRO_MOTOR); //Gera o clock no driver do motor
	if (cnt_timer0++ >=200) //100 pulsos em High
	{
		switch(_estado_Principal)
		{
			case(MOVE_PARA_ESTEIRA):
			bracoMovido = 1;
			break;
			case(MOVE_PARA_PRENSA):
			bracoMovido = 0;
			break;
		}
		//USART_Transmit("Deu certo também");
		TCCR0B = 0; //Para contagem
		cnt_timer0 = 0;
	}
}
/*###################################################################*/

/*######################## Comunicação Serial #######################*/
ISR(USART_RX_vect) //Interrupção ao receber dado serial
{
	char recebido = UDR0;
	if (_estado_Principal==HOME && pecas_a_fazer == 0) //Apenas quando em "HOME" e não tiverem peças programadas para serem fabricadas
	{			
		UDR0 = recebido; //Feedback no monitor serial
		dado_rx[index_rx++] = recebido; 

		if ((index_rx == 3 && recebido != '\r') || (recebido != '\r' && (recebido < 48 || recebido > 57))) //Filtra dados de entrada inválidos
		{
			USART_Transmit("\n\r");
			USART_Transmit("Fora do padrão, tente novamente");
			USART_Transmit("\n\r");
			for (int i = 0; i < 2; i++) dado_rx[i] = NULL; //Limpa o array
			index_rx = 0;
		} else {
			if (recebido == '\r') //Se recebido Enter
			{
				int num = atoi((char*)dado_rx); //Conversão para int
				pecas_a_fazer = num; //ATUALIZA PECAS A FABRICAR
				//if (num == 99) ConfigTimer(NORMAL); //DEBUG
				//if (num == 11) ConfigTimer(CTC); //DEBUG
				//AtualizaContagem(num); //Escreve número nos 7 Segmentos //DEBUG
				for (int i = 0; i < 2; i++) dado_rx[i] = NULL; //Limpa o array
				index_rx = 0;
				USART_Transmit("Fabricando...\n\r");
			}
		}
	} else {
		USART_Transmit("Máquina indisponível, aguarde...\n\r");
	}
}

void USART_Transmit(char *data) //Transmissão por pulling
{
	while (*data != '\0')
	{
		while (!(UCSR0A & (1<<UDRE0)));
		UDR0 = *data;
		data++;
	}
}
/*###################################################################*/

/*########################### 7-Segmentos ###########################*/
void AtualizaContagem(int contagem) //Escrita nos contadores de 7-segmentos
{
	
	clr_bit(PORTB,ST_CP); //Desativa o pino ST_CP
	
	int numero [16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
	int commit = 0;
	int display_1 = contagem/10;
	int display_2 = contagem%10;
	
	switch (display_2)
	{
		case (0):
			for (int x = 0; x<8; x++){
				numero[x] = valor_0[x];
			}
			break;
			
		case (1):
			for (int x = 0; x<8; x++){
				numero[x] = valor_1[x];
			}
			break;
			
		case (2):
			for (int x = 0; x<8; x++){
				numero[x] = valor_2[x];
			}
			break;
			
		case (3):
			for (int x = 0; x<8; x++){
				numero[x] = valor_3[x];
			}
			break;
			
		case (4):
			for (int x = 0; x<8; x++){
				numero[x] = valor_4[x];
			}
			break;
			
		case (5):
			for (int x = 0; x<8; x++){
				numero[x] = valor_5[x];
			}
			break;
			
		case (6):
			for (int x = 0; x<8; x++){
				numero[x] = valor_6[x];
			}
			break;
			
		case (7):
			for (int x = 0; x<8; x++){
				numero[x] = valor_7[x];
			}
			break;
			
		case (8):
			for (int x = 0; x<8; x++){
				numero[x] = valor_8[x];
			}
			break;
			
		case (9):
			for (int x = 0; x<8; x++){
				numero[x] = valor_9[x];
			}
			break;
			
		default:
			for (int x = 0; x<8; x++){
				numero[x] = valor_null[x];
			}
			break;
	
	}
	switch (display_1)
	{
		case (0):
			for (int x = 8; x<16; x++){
				numero[x] = valor_0[x-8];
			}
			break;
	
		case (1):
			for (int x = 8; x<16; x++){
				numero[x] = valor_1[x-8];
			}
			break;
	
		case (2):
			for (int x = 8; x<16; x++){
				numero[x] = valor_2[x-8];
			}
			break;
	
		case (3):
		for (int x = 8; x<16; x++){
			numero[x] = valor_3[x-8];
		}
		break;
	
		case (4):
		for (int x = 8; x<16; x++){
			numero[x] = valor_4[x-8];
		}
		break;
	
		case (5):
		for (int x = 8; x<16; x++){
			numero[x] = valor_5[x-8];
		}
		break;
	
		case (6):
		for (int x = 8; x<16; x++){
			numero[x] = valor_6[x-8];
		}
		break;
	
		case (7):
		for (int x = 8; x<16; x++){
			numero[x] = valor_7[x-8];
		}
		break;
	
		case (8):
		for (int x = 8; x<16; x++){
			numero[x] = valor_8[x-8];
		}
		break;
	
		case (9):
		for (int x = 8; x<16; x++){
			numero[x] = valor_9[x-8];
		}
		break;
	
		default:
		for (int x = 8; x<16; x++){
			numero[x] = valor_null[x-8];
		}
		break;
	}

	while (commit != 16)
	{
		clr_bit(PORTB,SH_CP);
		if (numero[commit] == 1)
		{
			set_bit(PORTB,DS);
		}
		else
		{
			clr_bit(PORTB,DS);
		}
		set_bit(PORTB,SH_CP);
		commit++;
	}
	set_bit(PORTB,ST_CP); //Empurra os dados
}
/*###################################################################*/


/*########################### Conversão AD ###########################*/
unsigned int ADC_read (btn_adc) //Leitura digital de PE ou botão ON/OFF
{
	switch (btn_adc)
	{
		case(PE):
			ADMUX |= (1 << MUX2)  | (1 << MUX1); 
			ADMUX &= ~(1 << MUX0); //Canal 6 no mux, PE = Parada de emergência
			break;
		
		case(ON):
			ADMUX |= (1 << MUX2)  | (1 << MUX1) | (1 << MUX0); //Canal 7 no mux, ON = Botão ON/OFF
			break;
	}
	
	ADCSRA |= (1 << ADSC); //Inicia conversão
	while (ADCSRA & (1 <<ADSC)); //Espera conversão finalizar	
	if (ADCW < 512) 
	{
		return 0; // Aberto
	} else {
		return 1; // Fechado
	}
}
/*###################################################################*/

/*########################### Display LCD ###########################*/
void AtualizaLCD() //Atualiza informações no layout do LCD quando houverem mudança nos valores
{
	char contagem[2];
	if ((_estado_Principal != _estadoAnterior) || (_estadoAnterior_Esteira != _estado_Esteira) || (pecas_anterior != pecas_a_fazer))
	{
		sprintf(contagem,"%d",pecas_a_fazer); //CONVERTE A QUANTIDADE DE PECAS A FAZER EM CHAR
		cmd_LCD(LCD_CMD_CLEAR_DISPLAY,LCD_CMD);
		escreve_LCD("PROG:");
		escreve_LCD(contagem);
		escreve_LCD(" "); //ESPAÇO ENTRE AS INFORMACOES
		escreve_LCD("EST:");
		if ((get_bit(PORTB,ESTEIRA)) == 0)
		{
			escreve_LCD("OFF");
		} 
		else
		{
			escreve_LCD("ON");
		}
		cmd_LCD(LCD_CMD_LINHA1COLUNA0, LCD_CMD);
		escreve_LCD("STATUS:");
		switch (_estado_Principal)
		{
			case(EMERGENCIA):
				escreve_LCD("EMERGEN!");
				break;
				
			case(OFF):
				escreve_LCD("OFF");
				break;
				
			case(HOME):
				escreve_LCD("HOME");
				break;
				
			case(MOVE_PARA_ESTEIRA):
				escreve_LCD("MOV P EST");
				break;
				
			case(DESCE_PARA_PEGAR):
				escreve_LCD("DESC EST");
				break;
				
			case(PEGA_PECA):
				escreve_LCD("PEGA PEC");
				break;
				
			case(SOBE_COM_PECA):
				escreve_LCD("SOBE EST");
				break;
				
			case(MOVE_PARA_PRENSA):
				escreve_LCD("MOV P PRE");
				break;
				
			case(DESCE_PECA):
				escreve_LCD("DESC PRE");
				break;
				
			case(SOLTA_PECA):
				escreve_LCD("SOLTA PEC");
				break;
				
			case(DESCE_PRENSA):
				escreve_LCD("PRENSA");
				break;
				
			case(SOBE_PRENSA):
				escreve_LCD("DESPRENSA");
				break;
				
		}
		_estadoAnterior = _estado_Principal;
		_estadoAnterior_Esteira = _estado_Esteira;
		pecas_anterior = pecas_a_fazer;
	}
}
/*###################################################################*/

/*####################### PROGRAMA PRINCIPAL ########################*/
int main(void)
{	
	//Config I/Os
	DDRB = 0b00001111;
	DDRC = 0b00111110;
	DDRD = 0b11111110;
	
	//Baud rate
	UBRR0L = VELOC;		// ou UBRR0
	UBRR0H = (VELOC>>8);	// ou UBRR0
	
	//padrao 9600, 8N1 ~ 8 bits, 1 stopbit, sem paridade
	UCSR0C = (1 << UCSZ00) | (1 << UCSZ01);
	UCSR0B = (1<<TXEN0) | (1<<RXEN0) | (1<<RXCIE0);
	
	//ADC
	ADMUX = (1 << REFS0); //VCC como referência
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); //Habilita ADC e presacaler 128 
				
	sei(); //Chave Geral ISRs
	
	inic_LCD_4bits(); //Inicializa Display
	
    while (1) 
    {
	//Ciclo principal - Lógica
		AtualizaLCD();
		AtualizaContagem(pecasFeitas);
		if ((_estado_Principal != EMERGENCIA) && (ADC_read(PE)==1)) //PARADA DE EMERGENCIA ACIONAMENTO
		{
			_estado_Principal = EMERGENCIA;
			USART_Transmit("EMERGENCIA\n\r");		
		}
		if ((_estado_Principal == EMERGENCIA) && (ADC_read(PE)==0)) //PARADA DE EMERGENCIA LIBERACAO
		{
			pecasFeitas = pecas_a_fazer = 0; //RESET NAS CONTAGENS
			_estado_Principal = HOME;
 			USART_Transmit("Informe a quantidade de peças a serem fabricadas: \n\r");
 			USART_Transmit("(Valores entre 1 e 99) \n\r");
		}
		if (((_estado_Principal==SETUP) || (_estado_Principal==HOME)) && (ADC_read(ON)==0) && (ADC_read(PE)==0)) //DESLIGANDO MÁQUINA
		{
			_estado_Principal = OFF;
		}
		if (((_estado_Principal== SETUP) || (_estado_Principal==OFF)) && (ADC_read(ON)==1) && (ADC_read(PE)==0))//LIGANDO MÁQUINA
		{
			_estado_Principal = HOME;
			if (pecas_a_fazer == 0)
			{
				USART_Transmit("Informe a quantidade de peças a serem fabricadas: \n\r");
				USART_Transmit("(Valores entre 1 e 99) \n\r");
			} 		    
		}
		if ((_estado_Principal==HOME) && (pecas_a_fazer > 0) && (get_bit(PINC,SENSOR_P)==0) && (get_bit(PINB,A1)==0) && (get_bit(PINB,B0)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = MOVE_PARA_ESTEIRA;
			AtualizaLCD(); //Caso já existam peças esperando na esteira, os valores do display não iriam acompanhar as mudanças do sistema em tempo habil sem este chamado da função
		}
		if ((_estado_Principal==MOVE_PARA_ESTEIRA) && (bracoMovido==1) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = DESCE_PARA_PEGAR;
		}
		if ((_estado_Principal==DESCE_PARA_PEGAR) && (get_bit(PINB,A0)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = PEGA_PECA;
		}
		if ((_estado_Principal==PEGA_PECA) && (pegaPeca==1) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = SOBE_COM_PECA;
		}
		if ((_estado_Principal==SOBE_COM_PECA) && (get_bit(PINB,A1)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = MOVE_PARA_PRENSA;
		}
		if ((_estado_Principal==MOVE_PARA_PRENSA) && (bracoMovido==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = DESCE_PECA;
		}
		if ((_estado_Principal==DESCE_PECA) && (get_bit(PINB,A0)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = SOLTA_PECA;
		}
		if ((_estado_Principal==SOLTA_PECA) && (pegaPeca==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = DESCE_PRENSA;
		}
		if ((_estado_Principal==DESCE_PRENSA) && (get_bit(PINB,B1)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = SOBE_PRENSA;
		}
		if ((_estado_Principal==SOBE_PRENSA) && (get_bit(PINB,B0)==0) && (ADC_read(ON)==1) && (ADC_read(PE)==0))
		{
			_estado_Principal = HOME; 
			pecasFeitas ++;
			if (pecasFeitas == pecas_a_fazer)
			{
				pecas_a_fazer = pecasFeitas = 0;
				USART_Transmit("Pedido Finalizado! \n\r");
			}
		}
		
	//Comando Principal
	switch (_estado_Principal)
	{
		case (EMERGENCIA): //NA EMERGÊNCIA A PRENSA E A ESTEIRA SEMPRE DESLIGAM 
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (OFF):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;

		case (HOME):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (MOVE_PARA_ESTEIRA):
			set_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			ConfigTimer(CTC); //MOVE O BRACO PARA A ESTEIRA
			break;
		
		case (DESCE_PARA_PEGAR):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (PEGA_PECA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			set_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			ConfigTimer(NORMAL); //PARA PEGAR A PECA
			break;
		
		case (SOBE_COM_PECA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			set_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (MOVE_PARA_PRENSA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			set_bit(PORTC,CMD_GARRA); //GARRA
			set_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			ConfigTimer(CTC); //MOVE O BRACO PARA A PRENSA
			break;
		
		case (DESCE_PECA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			set_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (SOLTA_PECA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			ConfigTimer(NORMAL); //PARA SOLTAR A PEÇA
			break;
		
		case (DESCE_PRENSA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			set_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		case (SOBE_PRENSA):
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			clr_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
		
		default:
			clr_bit(PORTC,CMD_DIR_MOTOR); //DIR MOTOR
			set_bit(PORTC,CMD_CIL_A); //CILINDRO A
			clr_bit(PORTC,CMD_GARRA); //GARRA
			clr_bit(PORTC,CMD_GIRO_MOTOR); //GIRO_MOTOR
			clr_bit(PORTC,PRENSA); //PRENSA
			//AtualizaContagem(_estadoPrincipal); //DEBUG
			break;
	}
	
		//Ciclo Auxiliar - Esteira
		if ((ADC_read(ON)==1) && (ADC_read(PE)==0) && (pecas_a_fazer != 0) 
		&& (_estado_Principal !=MOVE_PARA_ESTEIRA) && (_estado_Principal !=DESCE_PARA_PEGAR) 
		&& (_estado_Principal !=PEGA_PECA) && (_estado_Principal !=SOBE_COM_PECA) && (get_bit(PINC,SENSOR_P)==1))
		{
			set_bit(PORTB,ESTEIRA); //Liga Esteira
			_estado_Esteira = EST_LIGADA;
			} else {
			clr_bit(PORTB,ESTEIRA); //Desliga Esteira
			_estado_Esteira = EST_PARADA;
		}
	
    }
}
/*###################################################################*/
