/*
============================================================
Controle de Ventoinha com Medição de RPM de Alta Precisão
------------------------------------------------------------
Melhorias implementadas:

✓ Medição por período entre pulsos (micros)
✓ Média de 8 períodos
✓ Filtro exponencial (EMA)
✓ Rejeição de pulsos falsos
✓ Detecção de ventoinha parada
✓ Sem uso de String
✓ PWM sempre definido externamente pelo app (malha aberta ou malha
  fechada/PID rodando no lado do Python), recebido via "S:<0-255>"
✓ Liga/Desliga digital (sem relé): força PWM = 0 quando desligado, sem
  interromper a medição de RPM nem a comunicação serial
============================================================
*/

const byte PWM_PIN = 9;
const byte TACHO_PIN = 2;

const byte PULSES_PER_REV = 2;

// envia RPM a cada 100 ms
const unsigned long REPORT_INTERVAL = 100000UL;

// considera ventoinha parada após 1 segundo sem pulsos
const unsigned long FAN_TIMEOUT = 1000000UL;

// rejeita pulsos menores que isso (ruído)
const unsigned long MIN_PULSE_US = 6000;

// quantidade de períodos usados na média
const byte NUM_PERIODS = 8;

volatile unsigned long lastPulseTime = 0;
volatile unsigned long periodBuffer[NUM_PERIODS];
volatile byte periodIndex = 0;
volatile bool bufferFilled = false;

float rpmFiltered = 0.0;

unsigned long lastReport = 0;

int currentPWM = 0;

// Liga/desliga digital (sem relé). Quando falso, força PWM = 0 mas mantém
// a medição de RPM e a comunicação serial funcionando normalmente.
bool powerOn = true;

//==========================================================
void tachoISR()
{
    unsigned long now = micros();

    if (lastPulseTime != 0)
    {
        unsigned long period = now - lastPulseTime;

        if (period > MIN_PULSE_US)
        {
            periodBuffer[periodIndex] = period;

            periodIndex++;

            if (periodIndex >= NUM_PERIODS)
            {
                periodIndex = 0;
                bufferFilled = true;
            }
        }
    }

    lastPulseTime = now;
}

//==========================================================
void setup()
{
    Serial.begin(9600);

    pinMode(PWM_PIN, OUTPUT);
    pinMode(TACHO_PIN, INPUT_PULLUP);

    analogWrite(PWM_PIN, currentPWM);

    attachInterrupt(
        digitalPinToInterrupt(TACHO_PIN),
        tachoISR,
        FALLING);

    lastReport = micros();
}

//==========================================================
void loop()
{
    receiveCommands();

    applyPWM();

    unsigned long now = micros();

    if (now - lastReport >= REPORT_INTERVAL)
    {
        sendRPM();
        lastReport = now;
    }
}

//==========================================================
// Escreve o duty cycle atual no pino PWM, respeitando o estado de
// liga/desliga (força 0 quando desligado, sem afetar currentPWM).
void applyPWM()
{
    int pwmToWrite = powerOn ? currentPWM : 0;
    analogWrite(PWM_PIN, pwmToWrite);
}

//==========================================================
void receiveCommands()
{
    static char buffer[20];
    static byte index = 0;

    while (Serial.available())
    {
        char c = Serial.read();

        if (c == '\n' || c == '\r')
        {
            buffer[index] = '\0';

            if (strncmp(buffer, "S:", 2) == 0)
            {
                // Novo valor de PWM (malha aberta ou saída do PID de
                // malha fechada, calculado no app)
                int pwm = atoi(buffer + 2);
                currentPWM = constrain(pwm, 0, 255);
            }
            else if (strncmp(buffer, "P:", 2) == 0)
            {
                // Liga/desliga digital: 1 = ligado, 0 = desligado
                int power = atoi(buffer + 2);
                powerOn = (power != 0);
            }

            index = 0;
        }
        else
        {
            if (index < sizeof(buffer) - 1)
            {
                buffer[index++] = c;
            }
        }
    }
}

//==========================================================
float calculateRPM()
{
    noInterrupts();

    unsigned long lastPulse = lastPulseTime;

    bool filled = bufferFilled;

    byte n = filled ? NUM_PERIODS : periodIndex;

    unsigned long sum = 0;

    for (byte i = 0; i < n; i++)
        sum += periodBuffer[i];

    interrupts();

    if (lastPulse == 0)
        return 0;

    if ((micros() - lastPulse) > FAN_TIMEOUT)
        return 0;

    if (n == 0)
        return 0;

    float averagePeriod = (float)sum / n;

    float rpm =
        60000000.0 /
        (averagePeriod * PULSES_PER_REV);

    return rpm;
}

//==========================================================
void sendRPM()
{
    float rpm = calculateRPM();

    // filtro exponencial
    const float alpha = 0.15;

    rpmFiltered =
        alpha * rpm +
        (1.0 - alpha) * rpmFiltered;

    if (rpm < 1)
        rpmFiltered = 0;

    Serial.print("RPM:");
    Serial.println((int)(rpmFiltered + 0.5));
}
