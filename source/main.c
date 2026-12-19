/*
 * LF6 - FRDM-MCXN947 RevB, proiect led_blinky, core 0, detectie S00..S07 / S10..S17.
 * O singura bara pe oricare dintre porturi. Recalibreaza la mutare.
 * Identificarea portului nu determina automat orientarea stanga/dreapta.
 * Adaptare independenta dupa ModernityRejecter/NXP-Line-Follower
 * https://github.com/ModernityRejecter/NXP-Line-Follower/blob/dfda6da0db24f503ac7934b17a2215c9295af604/source/main.c
 * Idei: medie ponderata, PD, plafon pe drept, franare dupa variatia erorii,
 * accelerare limitata si pivotare. Implementare GPIO si calibrare locala.
 *
 * SW2 scurt pe alb, asteapta doua secunde. La fel pe negru.
 * ATENTIE: dupa calibrare valida, centrare 900 ms => pornire AUTOMATA.
 * Dupa pierdere poate reporni singur. SW2 pauza, inca o apasare reactiveaza.
 * Redu riscul de plecare neasteptata: pentru banc seteaza TEST_ONLY la 1.
 * D2 rosu: un puls alb, doua negru, trei asteapta linia. Nu folosi
 * breakpoints cu motoarele alimentate. RESET pentru o noua calibrare.
 */
#include "board.h"
#include "app.h"
#include "fsl_clock.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_debug_console.h"
#include <stdbool.h>
#include <stdint.h>

/* ===================== REGLAJE =====================
 * POS este in ordinea fizica dupa FLIP, 0 stanga ... 3500 centru ... 7000 dreapta.
 * BRUT include si canalele X. 0/1 brut este nivel electric, nu culoare.
 * Eroarea folosita intern de PID este in jumatati de pas intre senzori [-7,+7].
 * Pozitiv = linia este spre dreapta. Comenzile sunt procente PWM.
 * Reglati mai intai viteza si KP, apoi KD, la final KI si TRIM.
 */
/* Pozitii pe bara, in ordinea indicilor, inainte de FLIP_STEERING.
 * Echivalent normalizat -1, -5/7, -3/7, -1/7, +1/7, +3/7, +5/7, +1.
 * Pastram scara interna pentru a nu modifica reglajul PID.
 * Pot fi schimbate individual daca senzorii nu sunt echidistanti. */
static const float sensorWeight[8] = {
    -7.0f, -5.0f, -3.0f, -1.0f, 1.0f, 3.0f, 5.0f, 7.0f
};
#define SENSOR_PORT     -1      /* -1 automat, 0 S00-S07, 1 S10-S17 */
#define TEST_ONLY        0      /* 1: doar diagnostic, nu activeaza motoarele */
#define USE_VOTES        1      /* 0 acorda aceeasi incredere tuturor bitilor activi */
#define KP               6.5f   /* % / unitate */
#define KI               0.0f   /* PD implicit. De ex. 1.5f pentru PID complet */
#define KD               0.060f /* % * secunda / unitate */
#define I_LIMIT          6.0f   /* limita contributiei integrale (%) */
#define I_ZONE           2.5f   /* integreaza doar aproape de centru */
#define POS_FILTER_MS    5.0f   /* netezeste treptele senzorilor digitali */
#define D_LIMIT         10.0f   /* limita contributiei derivative (%) */
#define D_FILTER_MS     16.0f   /* constanta de timp, 0 dezactiveaza filtrul */
#define SETPOINT         0.0f   /* pozitia dorita a liniei fata de centrul barei */
#define DEADBAND         0.0f   /* erori ignorate in jurul pozitiei dorite */
#define CONTROL_MS       2U     /* dt masurat, control nominal la 500 Hz */

#define BASE_SPEED      43.0f
#define MAX_SPEED       75.0f   /* limita pentru fiecare roata */
#define MAX_TURN        34.0f   /* corectia maxima fata de viteza medie */
#define TRIM             0.0f   /* pozitiv vireaza la dreapta */
#define STRAIGHT_ZONE    1.0f   /* echivalent cu 500 pe scara 0..7000 */
#define BRAKE_GAIN       0.065f /* reducere PWM per unitate/secunda */
#define BRAKE_LIMIT     11.0f   /* reducere maxima, fara mers inapoi la franare */
#define MIN_BASE        32.0f   /* limita inferioara a vitezei medii in curba */
#define PWM_STEPS       20U     /* 10000 / 20 = 500 Hz, valori intre 10 si 100 */
#define M1_IS_LEFT       0      /* M1 = dreapta, M2 = stanga */
#define REVERSE_M1       0
#define REVERSE_M2       1      /* inversare confirmata la testul GPIO */
#define FLIP_STEERING    1      /* 1 daca ordinea fizica a senzorilor este inversa */

#define SAMPLES        240U     /* pe fiecare profil si suprafata */
#define CONSISTENCY     90U
#define SETTLE_MS      300U     /* dupa eliberarea SW2 */
#define PROFILE_MS      20U     /* dupa schimbarea rezistentei interne */
#define MIN_GOOD         5U     /* cerem si senzori in stanga, centru si dreapta */
#define WINDOW           5U     /* istoric la interval de 1 ms */
#define BLACK_ON         4U     /* minimum de voturi pentru negru */
#define BLACK_OFF        2U     /* maximum de voturi pentru alb */
#define BRIDGE_GAP       1      /* un singur senzor exclus intre doi activi */
#define MAX_LINE_WIDTH   6U     /* refuza o banda mai lata la urmarire */
#define CENTER_TOL       2      /* abatere maxima acceptata la pornire */
#define DEBOUNCE_MS     25U
#define PLACE_MS      1200U     /* timp minim de mutare de pe negru */
#define CENTER_MS      900U     /* centrare continua inainte de start automat */
#define LEARN_CENTER     1      /* invata referinta doar daca un canal central e exclus */
#define START_SPREAD     1.2f   /* miscarea maxima admisa in timpul centrarii */
#define ACCEL_PER_S     65.0f   /* crestere maxima PWM / secunda la revenirea pe drept */
#define EDGE_ERROR       6.0f   /* incetinire maxima la margine */
#define GAP_BIAS         1.0f   /* jumatate de pas spre zona oarba la disparitia benzii */
#define DIR_ERROR        2.0f   /* eroare minima pentru a memora partea liniei */
#define DIR_MEMORY_MS  100U     /* timpul maxim de la ultima abatere clara pana la pierdere */
#define COAST_MS        16U     /* tolereaza scurte goluri in banda */
#define GAP_FORWARD_MS  44U     /* continua lent printr-un gol alb, daca era pe centru */
#define STILL_MS        96U     /* fara directie, trece mai repede la asteptarea centrului */
#define SEARCH_MS      300U     /* limita totala de la ultima citire valida, include COAST_MS */
#define SEARCH_PWM      36.0f   /* prima faza, o singura roata */
#define PIVOT_AFTER_MS  90U     /* dupa acest timp rotile merg in sensuri opuse */
#define PIVOT_PWM       27.0f   /* 0 dezactiveaza pivotarea pe loc */
#define REVERSE_GUARD    8U     /* pauza in ms inainte de inversarea unei roti */
#define FIND_CYCLES      3U     /* confirmare la regasire in miscare */
#define AUTO_RESUME      1      /* 0 cere start manual dupa oprirea la pierdere */
#define RESUME_MS      700U     /* timp cu linia centrata inainte de repornire */
#define RESUME_TOL       2.0f   /* aceeasi toleranta geometrica la reluare */
#define WATCHDOG_MS     35U     /* opreste PWM daca bucla nu actualizeaza comanda */
#define REPORT_MS      500U     /* terminal 115200, cand robotul sta pe loc */
/* =================== SFARSIT REGLAJE =================== */

#if SENSOR_PORT < -1 || SENSOR_PORT > 1
#error "SENSOR_PORT trebuie sa fie -1, 0 sau 1"
#endif
#if PWM_STEPS < 10 || PWM_STEPS > 100
#error "Verifica PWM_STEPS"
#endif
#if PIVOT_AFTER_MS <= COAST_MS || PIVOT_AFTER_MS >= SEARCH_MS || REVERSE_GUARD < 2 || REVERSE_GUARD > 100
#error "Verifica schimbarea sensului si pivotarea"
#endif
#if SAMPLES < 1 || SAMPLES > 65535 || CONSISTENCY <= 50 || CONSISTENCY > 100 || MIN_GOOD < 3 || MIN_GOOD > 8
#error "Verifica parametrii de calibrare"
#endif
#if WINDOW < 1 || WINDOW > 16 || BLACK_ON > WINDOW || BLACK_OFF >= BLACK_ON || MAX_LINE_WIDTH < 1 || MAX_LINE_WIDTH > 7
#error "Verifica filtrul senzorilor"
#endif
#if CONTROL_MS < 1 || CONTROL_MS >= WATCHDOG_MS || WATCHDOG_MS > 255 || COAST_MS >= WATCHDOG_MS || GAP_FORWARD_MS > STILL_MS || STILL_MS <= COAST_MS || STILL_MS > SEARCH_MS
#error "Verifica temporizarile de control"
#endif
#if FIND_CYCLES < 1 || RESUME_MS < CONTROL_MS || (AUTO_RESUME != 0 && AUTO_RESUME != 1)
#error "Verifica parametrii de recuperare"
#endif
#if CENTER_MS < CONTROL_MS || PLACE_MS < WINDOW || (LEARN_CENTER != 0 && LEARN_CENTER != 1)
#error "Verifica timpul de pornire"
#endif

static bool SettingsOK(void)
{
    for (unsigned i = 0; i < 8; ++i) {
        if (!(sensorWeight[i] >= -7.0f && sensorWeight[i] <= 7.0f)) return false;
        if (i && sensorWeight[i] <= sensorWeight[i-1]) return false;
    }
    return KP >= 0 && KI >= 0 && KD >= 0 && D_FILTER_MS >= 0 &&
           I_LIMIT >= 0 && D_LIMIT >= 0 && MAX_TURN > 0 && DEADBAND >= 0 &&
           SETPOINT >= -7 && SETPOINT <= 7 && TRIM >= -MAX_TURN && TRIM <= MAX_TURN &&
           BRAKE_GAIN >= 0 && BRAKE_LIMIT >= 0 && STRAIGHT_ZONE >= 0 && STRAIGHT_ZONE < EDGE_ERROR && MIN_BASE > 0 && MIN_BASE <= BASE_SPEED &&
           BASE_SPEED < MAX_SPEED && MAX_SPEED <= 100 &&
           START_SPREAD > 0 && POS_FILTER_MS >= 0 && I_ZONE > 0 && ACCEL_PER_S > 0 &&
           PIVOT_PWM >= 0 && PIVOT_PWM <= MAX_SPEED && SEARCH_PWM > 0 && SEARCH_PWM <= MAX_SPEED && DIR_ERROR > 0 &&
           GAP_BIAS >= 0 && GAP_BIAS <= 2 && EDGE_ERROR >= DIR_ERROR && RESUME_TOL >= 0 && RESUME_TOL <= CENTER_TOL;
}

/* PWM semnat. Primul motor este dreapta. O singura intrare activa
 * per motor. La comutare se dezactiveaza mai intai iesirile vechi. */
#define M1_PIN (1UL << (REVERSE_M1 ? 24U : 25U))
#define M2_PIN (1UL << (REVERSE_M2 ? 27U : 26U))
#define M1_BACK (1UL << (REVERSE_M1 ? 25U : 24U))
#define M2_BACK (1UL << (REVERSE_M2 ? 26U : 27U))
#define MOTOR_MASK (15UL << 24U)

static volatile uint32_t ms;
static volatile uint8_t timeoutMs;
static volatile bool timedOut;

/* Cereri in miimi din perioada. Restul se distribuie intre perioade,
 * astfel si corectiile sub 5% au efect la 500 Hz. Fara float in ISR. */
static volatile int16_t request1, request2;
static uint8_t Pulse(uint16_t request, uint16_t *carry)
{
    if (!request) { *carry = 0; return 0; }
    uint32_t total = request * PWM_STEPS + *carry;
    *carry = (uint16_t)(total % 1000U);
    return (uint8_t)(total / 1000U);
}

void SysTick_Handler(void)
{
    static uint8_t phase, active1, active2, ticks;
    static uint16_t carry1, carry2;
    static uint32_t pin1, pin2;
    if (++ticks == 10U) {
        ticks = 0U;
        ++ms;
        if (timeoutMs && --timeoutMs == 0U) {
            request1 = request2 = 0U;
            GPIO_PortClear(GPIO0, MOTOR_MASK);
            timedOut = true;
        }
    }
    if (phase == 0U) {
        int a = request1, b = request2;
        pin1 = a < 0 ? M1_BACK : M1_PIN;
        pin2 = b < 0 ? M2_BACK : M2_PIN;
        active1 = Pulse((uint16_t)(a < 0 ? -a : a), &carry1);
        active2 = Pulse((uint16_t)(b < 0 ? -b : b), &carry2);
        uint32_t high = (active1 ? pin1 : 0U) | (active2 ? pin2 : 0U);
        GPIO_PortClear(GPIO0, MOTOR_MASK & ~high);
        GPIO_PortSet(GPIO0, high);
    } else {
        if (phase == active1) GPIO_PortClear(GPIO0, pin1);
        if (phase == active2) GPIO_PortClear(GPIO0, pin2);
    }
    if (++phase == PWM_STEPS) phase = 0U;
}

static float Clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Impune timp cu PWM zero la orice schimbare a semnului, inclusiv
 * la regasirea liniei. Nu se bazeaza pe momentul ultimului esantion. */
typedef struct { int sign; bool stopped; uint32_t offAt; } Wheel;
static Wheel wheelL, wheelR;
static int16_t Command(Wheel *w, float pwm, uint32_t now)
{
    pwm = Clamp(pwm, -MAX_SPEED, MAX_SPEED);
    int sign = (pwm > 0) - (pwm < 0);
    if (!sign || (w->sign && sign != w->sign)) {
        if (!w->stopped) { w->stopped = true; w->offAt = now; }
        if (!sign || now - w->offAt <= REVERSE_GUARD) return 0;
    }
    w->stopped = false;
    w->sign = sign;
    return (int16_t)(pwm * 10.0f + (sign < 0 ? -0.5f : 0.5f));
}
static void Drive(float left, float right)
{
    uint32_t now = ms;
    int16_t a = Command(&wheelL, TEST_ONLY ? 0 : left, now);
    int16_t b = Command(&wheelR, TEST_ONLY ? 0 : right, now);
    __disable_irq();
    if (timedOut) a = b = 0U;
    request1 = M1_IS_LEFT ? a : b;
    request2 = M1_IS_LEFT ? b : a;
    timeoutMs = (a || b) ? WATCHDOG_MS : 0U;
    /* Oprire imediata inclusiv cand o singura roata intra in pauza. */
    if (!request1) GPIO_PortClear(GPIO0, M1_PIN | M1_BACK);
    if (!request2) GPIO_PortClear(GPIO0, M2_PIN | M2_BACK);
    __enable_irq();
}

typedef struct {
    PORT_Type *port;
    GPIO_Type *gpio;
    uint8_t pin;
} InputPin;

/* Aceeasi ordine ca in pin_mux.h din kit. S01 imparte pinul cu LED-ul
 * albastru. Pastram P1_2 ca intrare. Pentru stare folosim doar LED rosu. */
static const InputPin sensors[16] = {
    {PORT0,GPIO0,31}, {PORT1,GPIO1,2}, {PORT2,GPIO2,7}, {PORT0,GPIO0,30},
    {PORT1,GPIO1,23}, {PORT0,GPIO0,29}, {PORT4,GPIO4,2}, {PORT4,GPIO4,3},
    {PORT3,GPIO3,21}, {PORT3,GPIO3,19}, {PORT3,GPIO3,17}, {PORT3,GPIO3,18},
    {PORT1,GPIO1,21}, {PORT3,GPIO3,20}, {PORT4,GPIO4,13}, {PORT3,GPIO3,16}
};
enum { NXP_CFG, NO_PULL, WEAK_UP, WEAK_DOWN, PROFILES };
static const char *profileName[] = {"NXP","V4","UP","DOWN"};
enum { BANKS=2, CONFIGS=BANKS*PROFILES };
static const char *bankName[BANKS]={"S00-S07","S10-S17"};
static uint32_t original[16];

static void SelectInput(unsigned profile)
{
    port_pin_config_t cfg = {
        .mux=kPORT_MuxAlt0, .inputBuffer=kPORT_InputBufferEnable,
        .pullSelect=kPORT_PullDisable
    };
    if (profile == WEAK_UP || profile == WEAK_DOWN) {
        cfg.pullSelect = profile==WEAK_UP ? kPORT_PullUp : kPORT_PullDown;
#if defined(FSL_FEATURE_PORT_PCR_HAS_PULL_VALUE) && FSL_FEATURE_PORT_PCR_HAS_PULL_VALUE
        cfg.pullValueSelect = kPORT_HighPullResistor;
#endif
    }
    for (unsigned i=0; i<16; ++i) {
        const InputPin *p = &sensors[i];
        if (profile == NXP_CFG) {
            volatile uint32_t *reg = &p->port->PCR[p->pin];
            *reg = (*reg & 0xFFFF0000UL) | (original[i] & 0xFFFFU);
        } else PORT_SetPinConfig(p->port,p->pin,&cfg);
    }
}

static void InitRobot(void)
{
    const gpio_pin_config_t input = {kGPIO_DigitalInput, 0U};
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0U};
    port_pin_config_t cfg = {
        .mux = kPORT_MuxAlt0, .inputBuffer = kPORT_InputBufferEnable,
        .pullSelect = kPORT_PullDisable
    };
    CLOCK_EnableClock(kCLOCK_Port0);
    CLOCK_EnableClock(kCLOCK_Port1);
    CLOCK_EnableClock(kCLOCK_Port2);
    CLOCK_EnableClock(kCLOCK_Port3);
    CLOCK_EnableClock(kCLOCK_Port4);
    for (unsigned pin = 24U; pin <= 27U; ++pin) {
        GPIO_PinInit(GPIO0, pin, &low);
        PORT_SetPinConfig(PORT0, pin, &cfg);
    }
    for (unsigned i=0; i<16; ++i) {
        const InputPin *p = &sensors[i];
        GPIO_PinInit(p->gpio,p->pin,&input);
        PORT_SetPinMux(p->port,p->pin,kPORT_MuxAlt0);
        p->port->PCR[p->pin] |= PORT_PCR_IBE_MASK;
        original[i]=p->port->PCR[p->pin];
    }
    cfg.pullSelect = kPORT_PullUp;
    PORT_SetPinConfig(PORT0, BOARD_SW2_GPIO_PIN, &cfg);
    GPIO_PinInit(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN, &input);

    cfg.pullSelect = kPORT_PullDisable;
    cfg.mux = kPORT_MuxAlt2;
    PORT_SetPinConfig(PORT1, 8U, &cfg);
    PORT_SetPinConfig(PORT1, 9U, &cfg);
    CLOCK_SetClkDiv(kCLOCK_DivFlexcom4Clk, 1U);
    BOARD_InitDebugConsole();
}

static uint8_t ReadBar(unsigned bank)
{
    uint8_t bits = 0U;
    for (unsigned i = 0; i < 8; ++i) {
        const InputPin *p = &sensors[bank*8U+i];
        bits |= (uint8_t)(GPIO_PinRead(p->gpio, p->pin) << i);
    }
    return bits;
}

typedef struct {
    float error, p, i, d, slope, turn, speed;
    uint32_t lastMs;
    bool valid;
} PidState;
static PidState pid;
static float reference = SETPOINT;

static void ResetPID(void)
{
    pid = (PidState){0};
}

static float AbsF(float x) { return x < 0 ? -x : x; }

/* Eroare pozitiva = linia este in dreapta. O comanda pozitiva accelereaza
 * stanga. Integralul se memoreaza direct in puncte procentuale PWM. */
static void UpdatePID(float position, uint32_t now)
{
    float raw = position - reference;
    uint32_t elapsed = now - pid.lastMs;
    bool continuous = pid.valid && elapsed > 0U && elapsed <= WATCHDOG_MS;
    float dt = (float)(continuous ? elapsed : CONTROL_MS) * 0.001f;
    float e = raw;
    if (continuous) {
        float k = dt / (dt + POS_FILTER_MS * 0.001f);
        e = pid.error + k * (raw - pid.error);
        float alpha = dt / (dt + D_FILTER_MS * 0.001f);
        pid.slope += alpha * ((e - pid.error) / dt - pid.slope);
    } else {
        pid.i = pid.slope = 0.0f;
        pid.speed = MIN_BASE;
    }
    pid.error = e;
    pid.valid = true;
    pid.lastMs = now;
    if (AbsF(e) <= DEADBAND) e = 0;
    pid.p = KP * e;
    pid.d = Clamp(KD * pid.slope, -D_LIMIT, D_LIMIT);

    /* Aceeasi geometrie ca 0..7000, pas 1000, mijloc 3500.
     * Panta filtrata este exprimata pe secunda, nu pe iteratie.
     * Taiem PWM la o schimbare rapida, dar nu inversam rotile aici. */
    float curve = Clamp((AbsF(e) - STRAIGHT_ZONE) / (EDGE_ERROR - STRAIGHT_ZONE), 0, 1);
    float brake = Clamp(BRAKE_GAIN * AbsF(pid.slope), 0, BRAKE_LIMIT);
    float target = BASE_SPEED - (BASE_SPEED - MIN_BASE) * curve - brake;
    if (AbsF(raw) >= EDGE_ERROR) target = MIN_BASE;
    pid.speed = Clamp(target, MIN_BASE, pid.speed + ACCEL_PER_S * dt);
    float speed = pid.speed;
    float limit = Clamp(MAX_SPEED - speed, 0, speed);
    if (limit > MAX_TURN) limit = MAX_TURN;

    /* Evita acumularea in saturatie. In viraje stranse descarca integrala. */
    if (AbsF(raw) > I_ZONE) pid.i *= 0.25f / (0.25f + dt);
    else if (continuous) {
        float change = KI * e * dt;
        float candidate = Clamp(pid.i + change, -I_LIMIT, I_LIMIT);
        float sum = TRIM + pid.p + candidate + pid.d;
        if (!((sum > limit && change > 0) || (sum < -limit && change < 0)))
            pid.i = candidate;
    }
    pid.turn = Clamp(TRIM + pid.p + pid.i + pid.d, -limit, limit);
    Drive(speed + pid.turn, speed - pid.turn);
}

enum Mode { WHITE, READ_WHITE, BLACK, READ_BLACK, PAUSED, FAILED,
            WAIT_LINE, RUNNING, LOST, FAULT };
static enum Mode mode = WHITE;
static uint32_t started, lastSeen;
static bool placed;
static unsigned centerSamples, centerWidth;
static float centerSum, lowPos, highPos;
static uint8_t lastMask, missedMask;
static const char *lostReason;
static int direction;
static uint32_t directionMs, centeredSince;
static bool searching, centering, shortGap;
static unsigned found, searches, returns, waits, restarts;

/* Indexarea unei configuratii: port * PROFILES + profil. Pe ambele
 * porturi citim simultan acelasi profil, separat pe alb si pe negru. */
static uint16_t ones[2][CONFIGS][8];
static unsigned samples, profile, selected;
static uint32_t profileSince;
static uint8_t good[CONFIGS], whiteHigh[CONFIGS], line, votes[8];
static bool usable[CONFIGS];
static uint8_t history[WINDOW], histIndex;

static void StopRobot(enum Mode reason)
{
    Drive(0, 0);
    ResetPID();
    searching = centering = false;
    direction = 0;
    if (reason == LOST) {
        ++waits;
        missedMask = line;
        lostReason = !missedMask ? "ALB" :
                     (missedMask == good[selected] ? "NEGRU COMPLET" : "BANDA AMBIGUA");
    }
    mode = reason;
    LED_RED_OFF();
}

static unsigned Count(uint8_t x)
{
    unsigned n = 0;
    while (x) { x &= (uint8_t)(x - 1U); ++n; }
    return n;
}

static void WaitForLine(uint32_t now)
{
    StopRobot(WAIT_LINE);
    started = now;
    placed = false;
    reference = SETPOINT;
}

/* Verificam fiecare profil separat, fara sa amestecam citiri de pe
 * configuratii electrice diferite. La egalitate preferam portul 0, apoi NXP. */
static void Evaluate(uint32_t now)
{
    const unsigned hi = (SAMPLES * CONSISTENCY + 99U) / 100U;
    const unsigned lo = SAMPLES - hi;
    unsigned best = 0;
    selected = NXP_CFG;
    for (unsigned k=0; k<CONFIGS; ++k) {
        unsigned contrast = 0;
        good[k] = whiteHigh[k] = 0;
        for (unsigned i=0; i<8; ++i) {
            unsigned w=ones[0][k][i], b=ones[1][k][i];
            uint8_t bit=(uint8_t)(1U<<i);
            if (w>=hi && b<=lo) whiteHigh[k] |= bit;
            else if (!(b>=hi && w<=lo)) continue;
            good[k] |= bit;
            contrast += w>b ? w-b : b-w;
        }
        unsigned n=Count(good[k]);
        usable[k] = (SENSOR_PORT == -1 || (int)(k/PROFILES)==SENSOR_PORT) &&
                    n>=MIN_GOOD && (good[k]&7U) && (good[k]&0x18U) && (good[k]&0xE0U);
        unsigned score = (10U*n + Count(good[k]&0x18U)) * SAMPLES + contrast;
        if (usable[k] && score>best) { best=score; selected=k; }
    }
    SelectInput(selected % PROFILES);
    line=histIndex=0;
    for(unsigned j=0;j<WINDOW;j++) history[j]=0;
    if (!best) StopRobot(FAILED);
    else if (TEST_ONLY) StopRobot(PAUSED);
    else WaitForLine(now);
}

static void BeginMeasure(bool black, uint32_t now)
{
    StopRobot(black ? READ_BLACK : READ_WHITE);
    for (unsigned k=0; k<CONFIGS; ++k) {
        if (!black) { usable[k]=false; good[k]=whiteHigh[k]=0; }
        for(unsigned i=0;i<8;i++) ones[black][k][i]=0;
    }
    started=profileSince=now;
    profile=NXP_CFG;
    samples=0;
    SelectInput(profile);
}

static void Measure(uint32_t now, const uint8_t raw[BANKS])
{
    if (now-started < SETTLE_MS || now-profileSince < PROFILE_MS) return;
    unsigned surface=(mode==READ_BLACK);
    for (unsigned g=0; g<BANKS; ++g) {
        unsigned k=g*PROFILES+profile;
        for (unsigned i=0;i<8;i++) ones[surface][k][i]+=(raw[g]>>i)&1U;
    }
    if (++samples < SAMPLES) return;
    samples=0;
    if (++profile < PROFILES) {
        SelectInput(profile);
        profileSince=now;
    } else if (surface) Evaluate(now);
    else { SelectInput(NXP_CFG); mode=BLACK; }
}

static void Filter(uint8_t raw)
{
    history[histIndex]=(raw^whiteHigh[selected]) & good[selected];
    histIndex=(uint8_t)((histIndex+1U)%WINDOW);
    uint8_t out=0;
    for (unsigned i=0;i<8;i++) {
        unsigned n=0;
        for (unsigned j=0;j<WINDOW;j++) n+=(history[j]>>i)&1U;
        votes[i]=(uint8_t)n;
        uint8_t bit=(uint8_t)(1U<<i);
        if(n>=BLACK_ON || (n>BLACK_OFF && (line&bit))) out|=bit;
    }
    line=out&good[selected];
}

/* Legam doar un gol de un senzor exclus intre doua citiri valide de negru.
 * O suprafata complet neagra sau complet alba nu indica directia. */
static uint8_t Track(void)
{
    uint8_t v = line;
    if (!usable[selected] || v == good[selected]) return 0;
    if (!BRIDGE_GAP) return v;
    return (uint8_t)(v | ((v << 1) & (v >> 1) & ~good[selected]));
}

/* Adaptare a mediei ponderate din laboratorul 10 pentru intrari digitale.
 * Masca reparata este folosita numai pentru verificarea formei benzii.
 * Un senzor exclus nu contribuie nici la suma, nici la numitor.
 * Frecventa de negru din fereastra este temporala, nu reflectanta analogica. */
static bool Position(float *pos)
{
    uint8_t band = Track();
    if (!band) return false;
    while (!(band & 1U)) band >>= 1;
    unsigned width = 0;
    while (band & 1U) { ++width; band >>= 1; }
    if (band || width > MAX_LINE_WIDTH) return false;

    float sum = 0.0f, weighted = 0.0f;
    for (unsigned i = 0; i < 8; ++i) {
        if (!(line & good[selected] & (1U << i))) continue;
        float confidence = USE_VOTES ? (float)votes[i] : 1.0f;
        sum += confidence;
        weighted += confidence * sensorWeight[i];
    }
    if (sum <= 0.0f) return false;
    *pos = (FLIP_STEERING ? -weighted : weighted) / sum;
    return true;
}

static bool Centered(float tolerance)
{
    /* Este necesara o detectie fizica in centru, chiar daca BRIDGE_GAP e activ. */
    if ((line & 0x81U) || !(line & 0x18U)) return false;
    float pos;
    return Position(&pos) && AbsF(pos - SETPOINT) <= tolerance;
}

static void StartTracking(uint32_t now)
{
    ResetPID();
    lastSeen = started = now;
    direction = 0;
    searching = centering = false;
    mode = RUNNING;
}

/* Nu porni pe negru, pe alb sau dintr-o singura citire. Centrul trebuie
 * sa fie vizibil si stabil pe intregul interval. */
static void CheckCenter(uint32_t now)
{
    bool resume = mode == LOST;
    if (resume && !AUTO_RESUME) return;
    if (!resume && !placed) {
        if (now - started < PLACE_MS) return;
        placed = true;
    }
    float p;
    float tolerance = resume ? RESUME_TOL : CENTER_TOL;
    if (!Centered(tolerance) || !Position(&p)) { centering=false; return; }
    if (!centering || p-lowPos > START_SPREAD || highPos-p > START_SPREAD) {
        centeredSince = now;
        lowPos = highPos = p;
        centerSum = 0.0f;
        centerSamples = 0;
        centering = true;
    }
    if (p < lowPos) lowPos = p;
    if (p > highPos) highPos = p;
    centerSum += p;
    ++centerSamples;
    if (now - centeredSince < (resume ? RESUME_MS : CENTER_MS)) return;

    if (!resume) {
        centerWidth = Count(line);
        searches = returns = waits = restarts = 0;
        /* Nu deplasam centrul geometric daca ambii senzori centrali sunt buni.
         * Cu unul lipsa, invatam unde se afla banda pe care o pune utilizatorul
         * sub robot. Nu reinvatam referinta in curbe sau dupa o deraiere. */
        reference = (LEARN_CENTER && (good[selected] & 0x18U) != 0x18U)
                  ? centerSum / (float)centerSamples : SETPOINT;
    } else ++restarts;
    StartTracking(now);
}

/* O singura celula activa langa o lacuna in calibrare: daca vecinul
 * din cealalta parte vede alb, banda poate continua sub senzorul exclus.
 * Nu inventam biti activi. Estimam doar directia in care a disparut. */
static int BlindSide(void)
{
    uint8_t v = line;
    if (Count(v) != 1 || (v & 0x81U)) return 0;
    bool lower = !(good[selected] & (v >> 1));
    bool higher = !(good[selected] & (v << 1));
    if (lower == higher) return 0;
    int side = lower ? -1 : 1;
    return FLIP_STEERING ? -side : side;
}

static void Follow(uint32_t now)
{
    float pos;
    bool valid = Position(&pos);
    uint32_t gap = now - lastSeen;
    if (!valid || searching) {
        if (gap >= SEARCH_MS || (!direction && gap >= STILL_MS)) { StopRobot(LOST); return; }
        if (!searching && gap < COAST_MS) return;
        if (!searching) {
            searching = true;
            found = 0;
            ++searches;
            ResetPID();
            if (lastSeen - directionMs > DIR_MEMORY_MS) direction = 0;
            shortGap = !direction && (lastMask & 0x18U);
        }
        if (gap >= GAP_FORWARD_MS || (!valid && line)) shortGap = false;
        if (!valid) {
            found = 0;
            /* Pe alb cautam spre ultima abatere. Negru complet, benzi
             * separate sau lipsa directiei nu justifica un viraj. */
            if (line || !direction) {
                direction = 0;
                /* Cu ultimul esantion aproape de centru, traversam numai
                 * un gol alb scurt. Fara comanda pe o banda ambigua. */
                if (shortGap) Drive(MIN_BASE, MIN_BASE);
                else Drive(0, 0);
            } else {
                /* Viraj pe o roata, apoi pivotare limitata in timp.
                 * Semnul este corectat deja prin FLIP_STEERING. */
                if (gap >= PIVOT_AFTER_MS && PIVOT_PWM > 0) {
                    Drive(direction * PIVOT_PWM, -direction * PIVOT_PWM);
                } else Drive(direction > 0 ? SEARCH_PWM : 0, direction < 0 ? SEARCH_PWM : 0);
            }
            return;
        }
        /* Nu prelungim cautarea la impulsuri izolate. */
        if (++found < FIND_CYCLES) {
            if (shortGap) Drive(MIN_BASE, MIN_BASE);
            else Drive(0, 0);
            return;
        }
        ++returns;
        searching = false;
        direction = 0;
    }
    lastSeen = now;
    lastMask = line;
    int side = BlindSide();
    if (side && centerWidth >= 2U)
        pos = Clamp(pos + side * GAP_BIAS, -7.0f, 7.0f);
    float delta = pos - reference;
    if (side && delta * side >= 0) {
        direction = side;
        directionMs = now;
    } else if (AbsF(delta) >= DIR_ERROR) {
        direction = delta > 0 ? 1 : -1;
        directionMs = now;
    }
    UpdatePID(pos, now);
}

/* Buton activ la 0, eveniment doar dupa apasare si eliberare stabile.
 * O apasare in timpul masurarii nu trece la pasul urmator. */
static void Button(uint32_t now, bool down)
{
    static bool armed, held;
    static uint32_t changed;
    static bool previous;
    if (down != previous) { previous = down; changed = now; }

    bool canStop = mode == WAIT_LINE || mode == RUNNING || mode == LOST;
    if (mode == READ_WHITE || mode == READ_BLACK || canStop) {
        armed = held = false;
        if (down && canStop) StopRobot(PAUSED);
        return;
    }
    if (now - changed < DEBOUNCE_MS) return;
    if (down) {
        if (armed) { armed = false; held = true; }
        return;
    }
    armed = true;
    if (!held) return;
    held = false;
    armed = false;
    if (mode == WHITE || mode == FAILED) BeginMeasure(false, now);
    else if (mode == BLACK) BeginMeasure(true, now);
    else if (TEST_ONLY && mode == PAUSED) BeginMeasure(false, now);
    else if (mode == PAUSED || mode == FAULT) {
        timedOut = false;
        WaitForLine(now);
    }
}

static void Control(uint32_t now, bool down, const uint8_t raw[BANKS])
{
    static uint32_t lastControl;
    Button(now, down);
    if (mode == READ_WHITE || mode == READ_BLACK) {
        Measure(now, raw);
        return;
    }
    Filter(raw[selected / PROFILES]);
    if ((mode == RUNNING || mode == LOST) && timedOut) { StopRobot(FAULT); return; }
    if (now - lastControl < CONTROL_MS) return;
    if (now - lastControl > WATCHDOG_MS) centering = false;
    lastControl = now;
    if (mode == WAIT_LINE || mode == LOST) CheckCenter(now);
    if (mode == RUNNING) Follow(now);
}

static void StatusLed(uint32_t now)
{
    unsigned t = now % 1600U;
    bool on;
    switch (mode) {
    case WHITE: on = t < 140U; break;
    case BLACK: on = t < 600U && t % 300U < 140U; break;
    case PAUSED: on = false; break;
    case WAIT_LINE: on = centering ? (now / 90U) % 2U : (t < 900U && t % 300U < 140U); break;
    case READ_WHITE: case READ_BLACK: on = true; break;
    case RUNNING: on = !searching || (now / 60U) % 2U; break;
    case LOST: on = centering ? (now / 75U) % 2U : t < 800U; break;
    default: on = (now / 120U) % 2U; break;
    }
    if (on) LED_RED_ON();
    else LED_RED_OFF();
}

/* Terminal 115200. Nu facem PRINTF in timpul controlului sau masuratorilor. */
static void Bits(uint8_t v, uint8_t valid, char out[9])
{
    for (unsigned i=0;i<8;i++)
        out[i]=(valid & (1U<<i)) ? (char)('0'+((v>>i)&1U)) : 'X';
    out[8]=0;
}
static void Summary(void)
{
    for (unsigned k=0;k<CONFIGS;k++) {
        char w[9],b[9],mask[9];
        unsigned hi=(SAMPLES*CONSISTENCY+99U)/100U;
        for(unsigned i=0;i<8;i++) {
            unsigned a=ones[0][k][i],d=ones[1][k][i];
            w[i]=a>=hi?'1':(a<=SAMPLES-hi?'0':'?');
            b[i]=d>=hi?'1':(d<=SAMPLES-hi?'0':'?');
            mask[i]=(good[k]&(1U<<i))?'+':'X';
        }
        w[8]=b[8]=mask[8]=0;
        PRINTF("%s %s ALB=%s NEGRU=%s OK=%d/8 %s %s\r\n",
               bankName[k/PROFILES],profileName[k%PROFILES],w,b,
               (int)Count(good[k]),mask,(k==selected && usable[k])?"SELECTAT":"");
    }
    if (mode==FAILED) PRINTF("STOP. Verifica distanta, cablul si alimentarea barei.\r\n");
    else if (TEST_ONLY) PRINTF("TEST_ONLY=1. Motoare dezactivate.\r\n");
    else PRINTF("AUTO: centreaza pe banda %d ms. SW2 pauza.\r\n",(int)CENTER_MS);
}
static void Report(const uint8_t raw[BANKS])
{
    static const char *labels[]={
        "ALB - SW2 scurt","","NEGRU - SW2 scurt","",
        TEST_ONLY?"TEST - SW2 reia pe alb":"PAUZA - SW2 reactiveaza",
        "CALIBRARE ESUATA - SW2 pe alb","AUTO - astept centrul","",
        AUTO_RESUME?"PIERDUT - AUTO la centru":"PIERDUT - SW2 pauza",
        "TIMEOUT - SW2 reactiveaza"
    };
    char bits0[9],bits1[9],view[9];
    Bits(raw[0],255,bits0);
    Bits(raw[1],255,bits1);
    PRINTF("LF6 | %s | BRUT S00-S07=%s S10-S17=%s",labels[mode],bits0,bits1);
    if (usable[selected]) {
        float p;
        Bits(line,good[selected],view);
        PRINTF(" | ACTIV=%s %s LINIE=%s",bankName[selected/PROFILES],
               profileName[selected%PROFILES],view);
        if(Position(&p)) {
            const char *where=Centered(mode==LOST?RESUME_TOL:CENTER_TOL)?"CENTRU":
                              (p<SETPOINT?"STG":"DR");
            PRINTF(" POS=%d %s",(int)(3500.5f+500.0f*p),where);
        } else PRINTF(" %s",line?"AMBIGUU":"ALB");
    }
    PRINTF("\r\n");
}

int main(void)
{
    BOARD_InitHardware();
    SysTick->CTRL = 0U;
    InitRobot();
    if (!SettingsOK()) {
        PRINTF("Configuratie PID invalida. Motoare oprite.\r\n");
        for (;;) {}
    }
    PRINTF("LF6 | FLIP=%d | AUTO_RESUME=%d | reluare %d ms | SW2 opreste si dezarmeaza.\r\n",
           FLIP_STEERING, AUTO_RESUME, (int)RESUME_MS);
    StopRobot(WHITE);
    if (SysTick_Config(SystemCoreClock / 10000U) != 0U) {
        PRINTF("SysTick error\r\n");
        for (;;) {}
    }
    uint32_t previous = 0U, printed = 0U;
    for (;;) {
        uint32_t now = ms;
        if (now == previous) { __WFI(); continue; }
        previous = now;
        uint8_t raw[BANKS]={0,0};
        /* La mers si in cautare doar portul selectat este citit.
         * La calibrare si afisare vedem ambele mufe. */
        if (mode == RUNNING) raw[selected/PROFILES]=ReadBar(selected/PROFILES);
        else { raw[0]=ReadBar(0); raw[1]=ReadBar(1); }
        enum Mode before = mode;
        Control(now, GPIO_PinRead(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN) == 0U, raw);
        StatusLed(now);
        if (mode == RUNNING || mode == READ_WHITE || mode == READ_BLACK)
            continue;
        if (before == RUNNING && mode == LOST)
            PRINTF("STOP: %s | ultima masca=%d | la oprire=%d | centru x100=%d\r\n",
                   lostReason, (int)lastMask, (int)missedMask, (int)(reference * 100.0f));
        if (before == RUNNING || (before == LOST && mode == PAUSED))
            PRINTF("Cautari %d | regasiri %d | opriri %d | reluari %d\r\n",
                   (int)searches, (int)returns, (int)waits, (int)restarts);
        if (before == READ_BLACK) {
            Summary();
            printed=now;
            continue;
        }
        if (before != mode || (!centering && now - printed >= REPORT_MS)) {
            printed = now;
            if (before == RUNNING) {
                raw[0]=ReadBar(0);
                raw[1]=ReadBar(1);
            }
            Report(raw);
        }
    }
}
