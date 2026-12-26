# CHRobo_V01
Versão de robo com 6 DoF + ESP32 C3 + Display 0,96" I2C
<img width="1127" height="492" alt="image" src="https://github.com/user-attachments/assets/a85c3fec-3716-4cd0-8adf-9bd6110f31c0" />
<img width="857" height="426" alt="image" src="https://github.com/user-attachments/assets/07290e63-48c4-4c05-bf8b-8cb13194e590" />
1. Tabela Completa de Componentes — CHRobo V02
 
        
Qtd.  Item          Componente                  Especificação                                           Observação
01    CI01          ESP32-C3 Super Mini         Placa microcontroladora principal                       (Wi-Fi + MQTT)
01    Disp01        Display OLED 0.96" I2C      Controlador SSD1306, endereço 0x3C, 128×64 pixels
03    S01-02-03     Servomotores (S1 a S3)      SG90 conforme carga do braço                            Padrão PWM 50 Hz (500–2500 µs)
03    S04-05-06     Servomotores (S3 a S6)      MG995/MG996R conforme carga do braço                    Padrão PWM 50 Hz (500–2500 µs)
01    BZ01          Buzzer                      Passivo (recomendado para o tom de 2200 Hz no código) 
03    Bt012-02-03   S01-S02-S03                 Botão Tátil (Push Button) Normalmente aberto (NA)       Funções: MENU, + e -
01    Ft01          Fonte Externa 5V            Exclusiva para alimentar os 6 servomotores              Recomendado 5V / 5A ou superior
01    Ld01          LED Azul Onboard            Já integrado no ESP32-C3 Super Mini                     GPIO 8, ativo em LOW
08    Jmp           Cabos Jumper / Bornes       Interligação de sinais, alimentação e GND comum
—


2. Lista Completa de Ligação (Pinagem)
Servomotores (Sinal PWM — Eixos S1 a S6)
• Servo S1 (Base): Fio de sinal → GPIO 4
• Servo S2 (Ombro): Fio de sinal → GPIO 3
• Servo S3 (Cotovelo): Fio de sinal → GPIO 2
• Servo S4 (Punho Roll): Fio de sinal → GPIO 1
• Servo S5 (Punho Pitch): Fio de sinal → GPIO 0
• Servo S6 (Garra): Fio de sinal → GPIO 5
Alimentação dos Servomotores
• Fios Vermelhos (VCC) de todos os 6 servos: → +5V da fonte externa (não ligar diretamente no pino 3.3V nem sobrecarregar o regulador do ESP32-C3)
• Fios Marrons/Pretos (GND) de todos os 6 servos: → GND da fonte externa
• Referência comum: GND da fonte externa → GND do ESP32-C3 Super Mini
Display OLED 0.96" I2C (SSD1306)
• VCC (OLED): → 3V3 do ESP32-C3 Super Mini
• GND (OLED): → GND do ESP32-C3 Super Mini
• SDA (OLED): → GPIO 6
• SCL (OLED): → GPIO 7
Buzzer (Aviso Sonoro)
• Positivo (+) do Buzzer: → GPIO 21
• Negativo (-) do Buzzer: → GND do ESP32-C3 Super Mini
Botões Físicos (Pull-up Interno Ativado no Firmware)
• Botão MENU: Um terminal → GPIO 20 | Outro terminal → GND
• Botão INCREMENTA (+): Um terminal → GPIO 9 | Outro terminal → GND
• Botão DECREMENTA (-): Um terminal → GPIO 10 | Outro terminal → GND
(Pressionar + e - juntos aciona o retorno simultâneo dos 6 servos para a posição Home a 10 °/s.)
Indicador de Status Wi-Fi
• LED Azul Onboard (GPIO 8): Não exige ligação externa — pisca buscando Wi-Fi e permanece aceso contínuo quando conectado.

Nota sobre UART: Os pinos GPIO 20 (U0RXD) e GPIO 21 (U0TXD) são desacoplados da UART0 pelo firmware no boot para funcionarem exclusivamente como
botão MENU e Buzzer. Por isso, evite manter adaptadores seriais externos conectados nesses dois pinos durante a operação.

De <https://gemini.google.com/u/1/app/149fe82ebe3a0b2c> 

<img width="1097" height="1820" alt="image" src="https://github.com/user-attachments/assets/da39d28d-3745-4548-9bc0-136990154420" />
