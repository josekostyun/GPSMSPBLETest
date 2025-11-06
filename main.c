#include <msp430.h>
#include <string.h>

// GPS buffer
#define GPS_BUFFER_SIZE 100
char gps_buffer[GPS_BUFFER_SIZE];
volatile int gps_idx = 0;
volatile char new_sentence = 0;

// GPS data
char latitude[12] = "0000000000";
char fix_status = '0';

// Function prototypes
void Initialize_Clock();
void Initialize_GPS_UART();
void Initialize_Bluetooth_UART();
void Bluetooth_sendChar(char c);
void Bluetooth_sendString(const char* str);
void parse_GPGGA(char *sentence);

int main(void)
{
    WDTCTL = WDTPW | WDTHOLD;        // Stop watchdog timer
    PM5CTL0 &= ~LOCKLPM5;             // Unlock GPIO pins

    // Initialize clock to 8MHz
    Initialize_Clock();

    // Initialize both UARTs
    Initialize_GPS_UART();           // UCA0 at 9600 baud
    Initialize_Bluetooth_UART();     // UCA1 at 115200 baud

    __enable_interrupt();

    Bluetooth_sendString("GPS Ready\r\n");

    while(1)
    {
        if(new_sentence)
        {
            new_sentence = 0;

            // Check if it's a GGA sentence
            if(strstr(gps_buffer, "GGA"))
            {
                parse_GPGGA(gps_buffer);

                // Send GPS data to Bluetooth
                Bluetooth_sendString("GPS: ");
                Bluetooth_sendString(gps_buffer);
                Bluetooth_sendString("\r\n");

                // Send parsed latitude and fix status
                if(fix_status != '0')
                {
                    Bluetooth_sendString("LAT: ");
                    Bluetooth_sendString(latitude);
                    Bluetooth_sendString(" FIX: ");
                    Bluetooth_sendChar(fix_status);
                    Bluetooth_sendString("\r\n");
                }
                else
                {
                    Bluetooth_sendString("NO FIX\r\n");
                }
            }

            gps_idx = 0;
        }
    }

    return 0;
}

// Initialize 8MHz clock
void Initialize_Clock(void)
{
    __bis_SR_register(SCG0);       // Disable FLL
    CSCTL3 = SELREF__REFOCLK;      // Set REFO as FLL reference source
    CSCTL0 = 0;                    // Clear DCO and MOD bits
    CSCTL1 &= ~(DCORSEL_7);        // Clear DCO frequency select bits
    CSCTL1 |= DCORSEL_3;           // Set DCO = 8MHz
    CSCTL2 = FLLD_0 + 243;         // FLLD = /1, FLL multiplier
    __delay_cycles(3);
    __bic_SR_register(SCG0);       // Enable FLL

    while(CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1)); // Wait until FLL is locked
}

// Initialize GPS UART on UCA0 (P1.6=RXD, P1.7=TXD at 9600 baud)
void Initialize_GPS_UART(void)
{
    // P1.6 = UCA0RXD (GPS TX -> MSP RX)
    // P1.7 = UCA0TXD (GPS RX -> MSP TX)
    P1SEL0 |= (BIT6 | BIT7);
    P1SEL1 &= ~(BIT6 | BIT7);

    UCA0CTLW0 = UCSWRST;                // Put in reset
    UCA0CTLW0 |= UCSSEL__SMCLK;         // SMCLK (8MHz)

    // Baud rate: 9600 with 8MHz SMCLK
    // 8000000/9600 = 833.33
    UCA0BRW = 52;                       // Clock prescaler with oversampling
    UCA0MCTLW = 0x4911;                 // UCBRSx=0x49, UCBRFx=1, UCOS16=1

    UCA0CTLW0 &= ~UCSWRST;              // Release reset
    UCA0IE |= UCRXIE;                   // Enable RX interrupt
}

// Initialize Bluetooth UART on UCA1 (P4.2=RXD, P4.3=TXD at 115200 baud)
void Initialize_Bluetooth_UART(void)
{
    // P4.2 = UCA1RXD (Bluetooth TX -> MSP RX)
    // P4.3 = UCA1TXD (Bluetooth RX -> MSP TX)
    P4SEL0 |= (BIT2 | BIT3);
    P4SEL1 &= ~(BIT2 | BIT3);

    UCA1CTLW0 = UCSWRST;                // Put in reset
    UCA1CTLW0 |= UCSSEL__SMCLK;         // SMCLK (8MHz)

    // Baud rate: 115200 with 8MHz SMCLK
    UCA1BR0 = 4;                        // UCBR0 value
    UCA1BR1 = 0;                        // UCBR1 value
    UCA1MCTLW = UCOS16 | UCBRF_5 | 0x5500; // Oversampling + modulation

    UCA1CTLW0 &= ~UCSWRST;              // Release reset
}

// Send character via Bluetooth (UCA1)
void Bluetooth_sendChar(char c)
{
    while(!(UCA1IFG & UCTXIFG));        // Wait for TX buffer ready
    UCA1TXBUF = c;
}

// Send string via Bluetooth (UCA1)
void Bluetooth_sendString(const char* str)
{
    while(*str)
    {
        Bluetooth_sendChar(*str++);
    }
}

// Parse GPGGA sentence
void parse_GPGGA(char *sentence)
{
    char *ptr = sentence;
    int field = 0;
    int idx = 0;

    while(*ptr)
    {
        if(*ptr == ',')
        {
            field++;
            idx = 0;
            ptr++;
            continue;
        }

        if(field == 2 && idx < 11)  // Latitude
        {
            latitude[idx++] = *ptr;
            latitude[idx] = '\0';
        }
        else if(field == 6)  // Fix quality
        {
            fix_status = *ptr;
        }

        ptr++;
    }
}

// GPS UART RX Interrupt (UCA0)
#pragma vector=EUSCI_A0_VECTOR
__interrupt void USCI_A0_ISR(void)
{
    switch(__even_in_range(UCA0IV, USCI_UART_UCTXCPTIFG))
    {
        case USCI_UART_UCRXIFG:
        {
            char c = UCA0RXBUF;

            if(c == '$')
            {
                gps_idx = 0;
                gps_buffer[gps_idx++] = c;
            }
            else if(c == '\n' || c == '\r')
            {
                if(gps_idx > 5)
                {
                    gps_buffer[gps_idx] = '\0';
                    new_sentence = 1;
                }
            }
            else if(gps_idx < GPS_BUFFER_SIZE - 1)
            {
                gps_buffer[gps_idx++] = c;
            }
            break;
        }
        default: break;
    }
}
