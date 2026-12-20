/*
 * MAZE16 | FRDM-MCXN947 RevB | core0 | invatare, fara bucle, grila la 90 grade
 * S00..S07, S02 mascat. Porneste dupa 5 s si centru stabil. SW2 opreste.
 * Implicit: invatare labirint, prioritate dreapta. Porneste automat!
 * Modurile de viraj opresc dupa o singura manevra confirmata.
 * Pentru cursa de invatare selecteaza MODE_MAZE. RESET intre probe.
 * La ambele viraje, pauza la PWM zero apoi sensuri opuse, compensare dreapta doar la 180.
 * Dupa principiul turn() din exemplul QTR primit: oprim avansul,
 * apoi rotim lent la apropierea benzii. Toate asteptarile sunt limitate.
 * La viteza mica folosim impulsuri de cuplu si pauze scurte.
 * La viraj, urmarim marginea si confirmam un centru stabil pe loc.
 * Dupa pivot, repornire scurta si reverificarea unui eventual capat.
 * Expirarea unui impuls taie PWM imediat. Watchdog separat la 35 ms.
 * Pe ramurile scurte, SHORT_BRANCH permite pozitionarea inainte de B.
 * Fara encodere, timpii sunt estimari. Verifica prima tura la sol, cu SW2 la indemana.
 * LED dupa oprire: 1 pivot, 2 aliniere, 3 banda pierduta, 4 alta
 * oprire (inclusiv marcaj lat), 5 iesire fata neconfirmata. SW2 stinge LED.
 * Dupa oprire: SW2 retransmite jurnalul. RESET sterge RAM si rearmeaza.
 * Ultimul rand STOP contine cauza, faza si ultima decizie confirmata.
 * D = dreapta, F = inainte, S = stanga, B = intoarcere la fundatura.
 * Detectia sosirii e provizorie. Nu ruleaza inca turele de viteza.
 * Nu folosi breakpoints cu motoarele alimentate. TEST_ONLY=1 pentru banc.
 * Adaptare independenta dupa ModernityRejecter/NXP-Line-Follower
 * https://github.com/ModernityRejecter/NXP-Line-Follower/blob/dfda6da0db24f503ac7934b17a2215c9295af604/source/main.c
 * Idei: medie ponderata, PD, plafon pe drept, franare dupa variatia erorii,
 * accelerare limitata si pivotare. Implementare GPIO si calibrare locala.
 *
 */
#include "board.h"
#include "app.h"
#include "fsl_clock.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_debug_console.h"
#include <stdbool.h>
#include <stdint.h>


/* Reglaje LF6 din fisierul testat. Comenzi in procente PWM.
 * Eroarea in jumatati de pas, pozitiva atunci cand banda este la dreapta. */
static const float sensorWeight[8] = {
    -7.0f, -5.0f, -3.0f, -1.0f, 1.0f, 3.0f, 5.0f, 7.0f
};
/* CONFIGURARE. Selecteaza un singur mod. TEST_ONLY are prioritate. */
#define MODE_CALIBRATION 0  /* opreste axul in primul nod, fara rotire */
#define MODE_LINE        1  /* urmareste linia pana la nod sau capat */
#define MODE_TURN_RIGHT  2  /* primul nod trebuie sa aiba dreapta */
#define MODE_TURN_LEFT   3  /* primul nod trebuie sa aiba stanga */
#define MODE_TURN_180    4  /* segment drept terminat in alb */
#define MODE_MAZE        5  /* invatare cu prioritate dreapta */
#ifndef ROBOT_MODE
#define ROBOT_MODE MODE_MAZE
#endif
/* La calibrare, daca axul trece de mijloc scade AXLE_MS cu 10.
 * Daca ramane inainte, creste cu 10. Ajusteaza apoi din 5 in 5.
 * Timpii sunt in ms, la aceeasi baterie, banda si viteza. */
#ifndef AXLE_MS
#define AXLE_MS 200U
#endif
#define SENSOR_PORT      0      /* 0 S00-S07, 1 S10-S17, masca fixa */
#ifndef BENCH_RIGHT
#define BENCH_RIGHT 0 /* 1: rotile suspendate, SW2 tinut = doar dreapta inapoi, max 500 ms */
#endif
#define TEST_ONLY        0      /* 1: doar diagnostic, nu activeaza motoarele */
#define USE_VOTES        1      /* 0 acorda aceeasi incredere tuturor bitilor activi */
#define KP               5.2f   /* % / unitate */
#define KI               0.0f   /* PD implicit. De ex. 1.5f pentru PID complet */
#define KD               0.045f /* % * secunda / unitate */
#define I_LIMIT          6.0f   /* limita contributiei integrale (%) */
#define I_ZONE           2.5f   /* integreaza doar aproape de centru */
#define POS_FILTER_MS    3.0f   /* netezeste treptele senzorilor digitali */
#define D_LIMIT         6.0f   /* limita contributiei derivative (%) */
#define D_FILTER_MS     16.0f   /* constanta de timp, 0 dezactiveaza filtrul */
#define SETPOINT         0.0f   /* pozitia dorita a liniei fata de centrul barei */
#define DEADBAND         0.0f   /* erori ignorate in jurul pozitiei dorite */
#define CONTROL_MS       1U     /* bucla de control la 1 kHz */
#define START_DELAY_MS    5000U

#define BASE_SPEED      26.0f
#define MAX_SPEED       75.0f   /* limita inclusiv la intrarea in viraj */
#define MAX_TURN        42.0f   /* corectia maxima fata de viteza medie */
#define TRIM             0.0f   /* pozitiv vireaza la dreapta */
#define STRAIGHT_ZONE    1.0f   /* echivalent cu 500 pe scara 0..7000 */
#define BRAKE_GAIN       0.065f /* reducere PWM per unitate/secunda */
#define BRAKE_LIMIT     11.0f   /* reducere maxima, fara mers inapoi la franare */
#define MIN_BASE        24.0f   /* limita inferioara a vitezei medii in curba */
#define PWM_STEPS       20U     /* 10000 / 20 = 500 Hz, valori intre 10 si 100 */
#define M1_IS_LEFT       0      /* M1 = dreapta, M2 = stanga */
#define REVERSE_M1       0
#define REVERSE_M2       1      /* inversare confirmata la testul GPIO */
#define FLIP_STEERING    1      /* 1 daca ordinea fizica a senzorilor este inversa */

#define WINDOW           3U     /* istoric la interval de 1 ms */
#define BLACK_ON         2U     /* minimum de voturi pentru negru */
#define BLACK_OFF        0U     /* maximum de voturi pentru alb */
#define BRIDGE_GAP       1      /* un singur senzor exclus intre doi activi */
#define MAX_LINE_WIDTH   6U     /* refuza o banda mai lata la urmarire */
#define CENTER_TOL       2      /* abatere maxima acceptata la pornire */
#define DEBOUNCE_MS     25U
#define ACCEL_PER_S     65.0f   /* crestere maxima PWM / secunda la revenirea pe drept */
#define EDGE_ERROR       6.0f   /* incetinire maxima la margine */
#define DIR_ERROR        0.7f   /* eroare minima pentru a memora partea liniei */
#define DIR_MEMORY_MS  100U     /* timpul maxim de la ultima abatere clara pana la pierdere */
#define SEARCH_MS        500U
#define SEARCH_PAUSE_MS   20U     /* oprire simetrica inainte de cautare pe loc */
/* La 90 grade se termina mai intai avansul de pozitionare al axei. */
#define RIGHT_LEAD_MS       0U    /* creste daca axul trece prea departe de nod */
#define LEFT_LEAD_MS        0U    /* avans redus optional dupa calibrare */
#define TURN_SETTLE_MS     75U    /* ambele roti oprite inainte de pivot */
#define KICK90_MS          12U
#define KICK90_PWM         70.0f
/* Sub pragul de mai jos, viteza medie este data de raportul
 * impuls/pauza. PWM instantaneu suficient pentru frecarea la pivot.
 * Nu presupunem ca un encoder confirma miscarea. */
#define SPIN_PULSE_PWM     62.0f
#define SPIN_PERIOD_MS     20U
#define SPIN_RETRY_MS      55U  /* fara progres pe acelasi senzor lateral */
#define SPIN_RETRY_PWM     70.0f
#define COAST90_MS         17U    /* lasam inertia sa scada la margine */
#define FINAL90_PWM        27.0f
#define FINISH_EDGE_MS    145U   /* rezerva unica pentru o banda deja observata */
#define EDGE_LOST_MS       96U    /* cautare inversa daca am vazut marginea, apoi alb */
#define CENTER90_WAIT_MS   16U    /* timp de observatie la primul senzor central */
#define CENTER90_PUSH_MS    8U    /* impuls limitat daca nu se ajunge la mijloc */
#define CENTER90_LOCK_MS   32U    /* citiri stabile dupa oprirea impulsului */
#define COAST180_MS        74U    /* lasa rotatia sa scada inainte de centru */
#define BRAKE180_MS       135U
#define APPROACH180_PWM    14.0f
#define APPROACH_HOLD_MS   80U
/* Doar la B cu dreapta in marsarier. Procent PWM in impuls, nu viteza. */
#define BACK_R_EXTRA_MS 6U  /* 14+6 din 20 ms la inceput, apoi 4+2; zero langa banda */
#if BACK_R_EXTRA_MS > 6U || BACK_R_EXTRA_MS%2U
#error "BACK_R_EXTRA_MS: 0, 2, 4 sau 6"
#endif
#define BACK_R_ADD_PWM     13.0f
#define BACK_L_KICK_PWM    70.0f
#define BACK_L_MAIN_PWM    62.0f  /* doar in faza rapida a intoarcerii */
#define KICK180_MS         20U
#define KICK180_PWM        75.0f
#define PIVOT_PWM          45.0f
#define BACK_PWM           47.0f
#define PIVOT_APPROACH     34.0f
/* Profil stanga: reducem viteza mai devreme si eliminam impulsul la centru. */
#define LEFT_BRAKE_MS 80U
#define LEFT_COAST_MS 32U
#define LEFT_KICK_MS  8U
#define LEFT_CRUISE_PWM 37.0f
#define LEFT_APPROACH_PWM 30.0f
#define LEFT_FINAL_PWM 19.0f
#define LEFT_LOCK_MS 55U
#define BRAKE90_MS        125U
#define BACK_SLOW_PWM     10.0f   /* 180: incetinire cand apare banda */
#define BACK_STILL_MS     50U   /* acelasi tipar central dupa oprire */
#define BACK_TRIM_PWM     18.0f /* impulsuri de corectie pe o linie vizibila */
#define BACK_LOCK_MS      72U     /* asteapta linia stabila cu ambele roti oprite */
#define REVERSE_GUARD    8U     /* pauza in ms inainte de inversarea unei roti */
#define FIND_CYCLES      3U     /* confirmare la regasire in miscare */
#define WATCHDOG_MS       35U
/* Confirmarile nu cumuleaza intervale in care nu s-au citit senzori. */
#define EXIT_BLIND_MS    250U  /* fereastra dupa pivot pentru lipsa S02 */
#define BLIND_PULSE_MS    40U  /* test local in directia senzorului exclus */
#define BLIND_SETTLE_MS   65U
#define MAX_SAMPLE_GAP_MS   2U
#define FOLLOW_WIDTH        3U    /* masura in pasi, inclusiv golul S02 */
#define REJOIN_JUMP         2.5f  /* eroare maxima intre doua citiri la revenire */
#define FRONT_VERIFY_MS   225U    /* timp maxim de cautare pe ax dupa un nod */
#define FRONT_SWEEP_MS     50U    /* cautare scurta pe ambele parti */
#define TRACE_SIZE         16U    /* ultimele schimbari, numai in RAM in mers */
#define SENSOR_MASK       0xFBU    /* 11011111 afisat in ordinea S00..S07 */
#define START_CENTER_MS   80U
#define MAX_VISITS        256U
#define RUN_LIMIT_MS      180000U
#define AXLE_MIN_MS       50U
#define AXLE_MAX_MS      480U
#define ROLL_MS           24U   /* estimare avans din inertie dupa oprire */
#define SHORT_BRANCH       1    /* 0 opreste repozitionarea inainte de B */
#define EXTRA_LIMIT_MS   260U   /* plafon absolut pentru repozitionare */
#define EXTRA_FRACTION     0.68f /* maxim ca fractie a distantei bara-ax */
#define GAP_BRIDGE_MS     12U   /* numai dupa apropiere centrata */
#define ALIGN_WAIT_MS     12U  /* timp de schimbare a sensului la corectie */
#define ALIGN_PWM         26.0f
#define ALIGN_FAR_PWM     32.0f
#define ALIGN_BUDGET_MS  420U  /* corectie locala, fara un alt tur complet */
#define CENTER_STILL_MS   17U   /* centrul nu se mai deplaseaza pe bara */
#define BLANK_HOLD_MS     14U   /* asteptam peste o intrerupere a citirii */
#define FIRST_SWEEP_MS    62U   /* cautare pe partea probabila */
#define EDGE_RETURN_MS   158U   /* revenire dupa trecerea completa peste linie */
#define ALIGN_BLIND_MS   275U   /* limita cumulata pe alb */
#define DEPART_MS         12U   /* impuls unic la repornire dupa oprire */
#define DEPART_PWM        39.0f
#define EXIT_WHITE_MS    120U   /* confirmam mai mult la iesirea din pivot */
#define REJOIN_MS         11U   /* repaus la schimbarea pivot -> mers inainte */
#define ALIGN_RESET_MS    18U  /* timp de stingere a miscarii dupa corectie */
#define PROBE_GRACE_MS    30U
#define MARK_RATIO         1.90f /* oprire prudenta la bara lata fara continuare */
#define EDGE_GAIN          2.8f
#define NODE_PWM          28.0f
#define ARM_MS            4U       /* confirmarea fiecarei laturi */
#define EXIT_MS           12U      /* centru sau alb stabil dupa banda transversala */
#define REARM_MS          18U      /* separatie minima dupa un viraj */
#define APPROACH_MS       20U      /* linie centrata inainte de o fundatura */
#define END_WHITE_MS      45U      /* alb stabil putin mai scurt pentru fundatura */
#define STOP_WIDE_MS      185U     /* oprire prudenta pe negru complet persistent */
#define FINISH_IS_PAD     0        /* 1 doar daca o zona neagra mare e sosirea */
#define BACK_SETTLE_MS    75U      /* doar la 180, pauza inainte de inversare */
#define TURN_MIN_MS       85U      /* ignoram ramura veche la 90 grade */
#define BACK_MIN_MS       190U     /* timp minim la 180 grade */
#define TURN_MAX_MS       900U
#define BACK_MAX_MS       1750U
#define TURN_CLEAR_MS     12U      /* centrul trebuie parasit inainte de recaptura */
#define TURN_LOCK_MS      12U       /* confirmare cu rotile oprite */
#define TURN_SLOW_PWM     22.0f
#define TURN_TOL          1.2f
#define BACK_SIGN         1        /* +1 intoarcere spre dreapta */

#if BACK_STILL_MS > BACK_LOCK_MS || CENTER_STILL_MS > CENTER90_LOCK_MS || CENTER_STILL_MS > BACK_LOCK_MS || REJOIN_MS <= REVERSE_GUARD || DEPART_MS+2U > WATCHDOG_MS || DEPART_MS < 1U
#error "Verifica centrarea si repornirea."
#endif
#if BLANK_HOLD_MS < ALIGN_WAIT_MS || FIRST_SWEEP_MS <= REVERSE_GUARD || EDGE_RETURN_MS <= EDGE_LOST_MS || EDGE_RETURN_MS+BLANK_HOLD_MS >= ALIGN_BLIND_MS || ALIGN_BLIND_MS >= ALIGN_BUDGET_MS || EXIT_WHITE_MS < END_WHITE_MS || EXIT_WHITE_MS >= SEARCH_MS
#error "Verifica ferestrele de cautare."
#endif
#if SPIN_PERIOD_MS < 6U || SPIN_PERIOD_MS+2U > WATCHDOG_MS || SPIN_PERIOD_MS%2U || SPIN_RETRY_MS <= SPIN_PERIOD_MS
#error "Verifica profilul de cuplu."
#endif
#if COAST90_MS >= TURN_MAX_MS || COAST180_MS >= BACK_MAX_MS || CENTER90_PUSH_MS+2U > WATCHDOG_MS || CENTER90_WAIT_MS <= REVERSE_GUARD || CENTER90_LOCK_MS <= CENTER90_WAIT_MS
#error "Verifica profilurile de pivot"
#endif
#if MAX_SAMPLE_GAP_MS < CONTROL_MS || MAX_SAMPLE_GAP_MS >= WATCHDOG_MS || TRACE_SIZE < 1 || TRACE_SIZE > 128
#error "Verifica esantionarea si jurnalul"
#endif
#if FOLLOW_WIDTH < 2 || FOLLOW_WIDTH > MAX_LINE_WIDTH || FRONT_SWEEP_MS <= REVERSE_GUARD || FRONT_VERIFY_MS <= 3U*FRONT_SWEEP_MS
#error "Verifica revenirea pe banda"
#endif
#if BACK_SETTLE_MS <= REVERSE_GUARD || TURN_SETTLE_MS <= REVERSE_GUARD || KICK90_MS < 1U || KICK90_MS+2U > WATCHDOG_MS || KICK180_MS+2U > WATCHDOG_MS || KICK180_MS < 1U
#error "Verifica impulsurile si protectia la inversare"
#endif
#if RIGHT_LEAD_MS > AXLE_MIN_MS/2 || LEFT_LEAD_MS > AXLE_MIN_MS/2 || KICK90_MS > 32U || KICK180_MS > 32U
#error "Impuls sau avans excesiv"
#endif
#if SENSOR_PORT < 0 || SENSOR_PORT > 1 || (SENSOR_MASK & 0xDBU) != 0xDBU
#error "Sunt necesare ambele capete, vecinii lor si centrul."
#endif
#if ROBOT_MODE < MODE_CALIBRATION || ROBOT_MODE > MODE_MAZE
#error "ROBOT_MODE invalid"
#endif
#if LEFT_KICK_MS >= LEFT_BRAKE_MS || LEFT_KICK_MS>32U || LEFT_BRAKE_MS>=TURN_MAX_MS || LEFT_COAST_MS>=TURN_MAX_MS || LEFT_LOCK_MS<1
#error "Profil stanga invalid"
#endif
#if BRAKE90_MS >= TURN_MAX_MS || BRAKE180_MS >= BACK_MAX_MS || KICK90_MS>=TURN_MIN_MS || KICK180_MS>=BACK_MIN_MS
#error "Timpi de pivot incorecti"
#endif
#if AXLE_MIN_MS <= ARM_MS+EXIT_MS || AXLE_MS<AXLE_MIN_MS || AXLE_MS>AXLE_MAX_MS || STOP_WIDE_MS <= ARM_MS || ARM_MS < 1 || EXIT_MS < 1
#error "Verifica timpii de analiza."
#endif
#if TURN_MIN_MS >= TURN_MAX_MS || BACK_MIN_MS >= BACK_MAX_MS || TURN_CLEAR_MS < 1 || TURN_LOCK_MS < 1 || (BACK_SIGN != 1 && BACK_SIGN != -1)
#error "Verifica timpii de pivot."
#endif
#if CONTROL_MS != 1 || MAX_VISITS < 1 || MAX_VISITS > 1024 || END_WHITE_MS <= GAP_BRIDGE_MS || GAP_BRIDGE_MS >= WATCHDOG_MS || ALIGN_WAIT_MS <= REVERSE_GUARD || TURN_LOCK_MS <= REVERSE_GUARD || END_WHITE_MS >= SEARCH_MS || FIND_CYCLES < 1 || WATCHDOG_MS > 255 || WATCHDOG_MS < 2
#error "Verifica esantionarea, memoria si limitarile."
#endif
#if PWM_STEPS < 10 || PWM_STEPS > 100
#error "Verifica PWM_STEPS"
#endif
#if SEARCH_PAUSE_MS <= REVERSE_GUARD || SEARCH_PAUSE_MS >= SEARCH_MS/2 || BACK_LOCK_MS <= REVERSE_GUARD || REVERSE_GUARD < 2 || REVERSE_GUARD > 100
#error "Verifica schimbarea sensului si pivotarea"
#endif
#if WINDOW < 1 || WINDOW > 16 || BLACK_ON > WINDOW || BLACK_OFF >= BLACK_ON || MAX_LINE_WIDTH < 1 || MAX_LINE_WIDTH > 7
#error "Verifica filtrul senzorilor"
#endif
static bool SettingsOK(void)
{
    for (unsigned i = 0; i < 8; ++i) {
        if (!(sensorWeight[i] >= -7.0f && sensorWeight[i] <= 7.0f)) return false;
        if (i && sensorWeight[i] <= sensorWeight[i-1]) return false;
    }
    return DEPART_PWM>=MIN_BASE && DEPART_PWM<=MAX_SPEED && SPIN_PULSE_PWM>=FINAL90_PWM && SPIN_PULSE_PWM>=BACK_SLOW_PWM &&
           SPIN_RETRY_PWM>=SPIN_PULSE_PWM && SPIN_RETRY_PWM<=MAX_SPEED &&
           REJOIN_JUMP>0 && KICK90_PWM>=PIVOT_PWM && KICK90_PWM<=MAX_SPEED &&
           KICK180_PWM>=BACK_PWM && KICK180_PWM<=MAX_SPEED &&
           BACK_R_ADD_PWM>=0 && BACK_R_ADD_PWM<=MAX_SPEED-SPIN_PULSE_PWM &&
           BACK_L_MAIN_PWM>=BACK_PWM && BACK_L_MAIN_PWM<=SPIN_PULSE_PWM &&
           BACK_L_KICK_PWM>=BACK_PWM && BACK_L_KICK_PWM<=KICK180_PWM &&
           PIVOT_APPROACH>0 && PIVOT_APPROACH<=PIVOT_PWM && FINAL90_PWM>0 && FINAL90_PWM<=PIVOT_PWM &&
           APPROACH180_PWM>=BACK_SLOW_PWM && APPROACH180_PWM<=BACK_PWM &&
           EDGE_GAIN>=0 && EXTRA_FRACTION>=0 && EXTRA_FRACTION<1 &&
           BACK_TRIM_PWM>0 && BACK_TRIM_PWM<=ALIGN_PWM && ALIGN_PWM>0 && ALIGN_PWM<=ALIGN_FAR_PWM && ALIGN_FAR_PWM<=MAX_SPEED && MARK_RATIO>1 &&
           KP >= 0 && KI >= 0 && KD >= 0 && D_FILTER_MS >= 0 &&
           I_LIMIT >= 0 && D_LIMIT >= 0 && MAX_TURN > 0 && DEADBAND >= 0 &&
           SETPOINT >= -7 && SETPOINT <= 7 && TRIM >= -MAX_TURN && TRIM <= MAX_TURN &&
           BRAKE_GAIN >= 0 && BRAKE_LIMIT >= 0 && STRAIGHT_ZONE >= 0 && STRAIGHT_ZONE < EDGE_ERROR && MIN_BASE > 0 && MIN_BASE <= BASE_SPEED &&
           BASE_SPEED < MAX_SPEED && MAX_SPEED <= 100 &&
           TURN_TOL > 0 && TURN_SLOW_PWM > 0 && TURN_SLOW_PWM <= PIVOT_PWM && POS_FILTER_MS >= 0 && I_ZONE > 0 && ACCEL_PER_S > 0 &&
           PIVOT_PWM >= 0 && PIVOT_PWM <= MAX_SPEED && BACK_SLOW_PWM > 0 && BACK_SLOW_PWM <= BACK_PWM &&
           DIR_ERROR > 0 &&
           EDGE_ERROR >= DIR_ERROR && NODE_PWM > 0 && NODE_PWM <= MAX_SPEED;
}

/* PWM semnat. Primul motor este dreapta. O singura intrare activa
 * per motor. La comutare se dezactiveaza mai intai iesirile vechi. */
#define M1_PIN (1UL << (REVERSE_M1 ? 24U : 25U))
#define M2_PIN (1UL << (REVERSE_M2 ? 27U : 26U))
#define M1_BACK (1UL << (REVERSE_M1 ? 25U : 24U))
#define M2_BACK (1UL << (REVERSE_M2 ? 26U : 27U))
#define MOTOR_MASK (15UL << 24U)

static volatile uint32_t ms;
static volatile uint8_t timeoutMs, pulseMs;
static volatile uint32_t pulseCuts;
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
        /* O comanda scurta expira independent de protectia buclei.
         * Ambele taie iesirile. Doar o bucla blocata impune RESET. */
        bool stale = timeoutMs && --timeoutMs == 0U;
        bool ended = pulseMs && --pulseMs == 0U;
        if (stale || ended) {
            request1 = request2 = 0;
            GPIO_PortClear(GPIO0, MOTOR_MASK);
            if (stale) timedOut=true;
            else ++pulseCuts;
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
static int16_t Command(Wheel *w, float pwm, uint32_t now, float limit)
{
    pwm = Clamp(pwm, -limit, limit);
    int sign = (pwm > 0) - (pwm < 0);
    if (!sign || (w->sign && sign != w->sign)) {
        if (!w->stopped) { w->stopped = true; w->offAt = now; }
        if (!sign || now - w->offAt <= REVERSE_GUARD) return 0;
    }
    w->stopped = false;
    w->sign = sign;
    return (int16_t)(pwm * 10.0f + (sign < 0 ? -0.5f : 0.5f));
}
static void Output(float left, float right, float limit, uint32_t ttl)
{

    uint32_t now = ms;
    int16_t a = Command(&wheelL, TEST_ONLY ? 0 : left, now, limit);
    int16_t b = Command(&wheelR, TEST_ONLY ? 0 : right, now, limit);
    __disable_irq();
    if (timedOut) a = b = 0U;
    request1 = M1_IS_LEFT ? a : b;
    request2 = M1_IS_LEFT ? b : a;
    pulseMs=(a || b)?(uint8_t)ttl:0U;
    timeoutMs=(a || b)?WATCHDOG_MS:0U;
    /* Oprire imediata inclusiv cand o singura roata intra in pauza. */
    if (!request1) GPIO_PortClear(GPIO0, M1_PIN | M1_BACK);
    if (!request2) GPIO_PortClear(GPIO0, M2_PIN | M2_BACK);
    __enable_irq();
}

static void Drive(float left, float right)
{
    Output(left,right,MAX_SPEED,WATCHDOG_MS);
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
    /* Un singur senzor central nu cere o smucitura. La exterior
     * castigul creste, fara a schimba sensul rotilor pe un segment. */
    float outside=Clamp((AbsF(e)-1.0f)/4.0f,0,1);
    pid.p = (KP+EDGE_GAIN*outside)*e;
    pid.d = Clamp(KD * pid.slope, -D_LIMIT, D_LIMIT);

    /* Aceeasi geometrie ca 0..7000, pas 1000, mijloc 3500.
     * Panta filtrata este exprimata pe secunda, nu pe iteratie.
     * Taiem PWM la o schimbare rapida, dar nu inversam rotile aici. */
    float curve = Clamp((AbsF(e) - STRAIGHT_ZONE) / (EDGE_ERROR - STRAIGHT_ZONE), 0, 1);
    float brake = Clamp(BRAKE_GAIN * AbsF(pid.slope), 0, BRAKE_LIMIT);
    float target = BASE_SPEED - (BASE_SPEED - MIN_BASE) * curve - brake;
    if (AbsF(raw) >= EDGE_ERROR) target = MIN_BASE;
    pid.speed = Clamp(target, MIN_BASE, BASE_SPEED);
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


static uint8_t line, votes[8], history[WINDOW], histIndex;
static unsigned Count(uint8_t x)
{
    unsigned n = 0;
    while (x) { x &= (uint8_t)(x - 1U); ++n; }
    return n;
}

static void Filter(uint8_t raw)
{
    history[histIndex]=raw & SENSOR_MASK;
    histIndex=(uint8_t)((histIndex+1U)%WINDOW);
    uint8_t out=0;
    for (unsigned i=0;i<8;i++) {
        unsigned n=0;
        for (unsigned j=0;j<WINDOW;j++) n+=(history[j]>>i)&1U;
        votes[i]=(uint8_t)n;
        uint8_t bit=(uint8_t)(1U<<i);
        if(n>=BLACK_ON || (n>BLACK_OFF && (line&bit))) out|=bit;
    }
    line=out&SENSOR_MASK;
}

/* Legam doar un gol de un senzor exclus intre doua citiri valide de negru.
 * O suprafata complet neagra sau complet alba nu indica directia. */
static uint8_t Track(void)
{
    uint8_t v = line;
    if (v == SENSOR_MASK) return 0;
    if (!BRIDGE_GAP) return v;
    return (uint8_t)(v | ((v << 1) & (v >> 1) & ~SENSOR_MASK));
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
        if (!(line & SENSOR_MASK & (1U << i))) continue;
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

/* O singura celula activa langa o lacuna in calibrare: daca vecinul
 * din cealalta parte vede alb, banda poate continua sub senzorul exclus.
 * Nu inventam biti activi. Estimam doar directia in care a disparut. */
static int BlindSide(void)
{
    uint8_t v = line;
    if (Count(v) != 1 || (v & 0x81U)) return 0;
    bool lower = !(SENSOR_MASK & (v >> 1));
    bool higher = !(SENSOR_MASK & (v << 1));
    if (lower == higher) return 0;
    int side = lower ? -1 : 1;
    return FLIP_STEERING ? -side : side;
}
/* Directiile sunt sferturi de cerc, pozitive spre dreapta. Iesirile
 * sunt relative la intrare. Drumul de intrare nu se trece in exits. */
enum { F=0, D=1, B=2, S=3 };
#define BITDIR(d) (1U << (d))
static const char letter[]="FDBS";
typedef struct {
    uint32_t when, width, pivot, advance, firstHit, corrections;
    uint8_t exits, move;
} Visit;
static Visit logbook[MAX_VISITS], pending;
static unsigned visits;
static char rawPath[MAX_VISITS+1], reduced[MAX_VISITS+1];
static uint8_t reducedExits[MAX_VISITS];

/* Analiza DUPA oprire. Reducem numai A-B-C. A si C trebuie sa descrie
 * acelasi nod in sisteme de referinta rotite. Presupunem un arbore,
 * deci intre ele B semnifica revenirea pe aceeasi muchie. Un B rezultat
 * dintr-o reducere poate inchide la randul lui o excursie mai lunga. */
static bool Preview(void)
{
    unsigned n=0;
    for (unsigned i=0;i<visits;i++) {
        unsigned a=logbook[i].move, exits=logbook[i].exits;
        while (n>=2 && reduced[n-1]=='B' && a!=B && reduced[n-2]!='B') {
            unsigned before=reduced[n-2]=='D'?D:(reduced[n-2]=='S'?S:F);
            unsigned origin=reducedExits[n-2] | BITDIR(B);
            unsigned shift=(before+B)&3U;
            unsigned now=exits | BITDIR(B);
            unsigned rotated=((now<<shift)|(now>>(4U-shift))) & 15U;
            if (rotated!=origin) { reduced[0]=0; return false; }
            a=(shift+a)&3U;
            exits=reducedExits[n-2];
            n-=2;
        }
        reduced[n]=letter[a];
        reducedExits[n++]=(uint8_t)exits;
    }
    reduced[n]=0;
    return true;
}

typedef enum { WAIT_START, TRACKING, CHECK_NODE, CHECK_END, RECOVER,
               SETTLE, PIVOT, HALTED, EXTEND, VERIFY_FRONT } Phase;
static Phase phase=WAIT_START;
static const char *reason;
static uint32_t runAt, lastSeen, stateAt, dirAt, lastVisit;
static int direction;
static unsigned recoveries, bridges, rescans;
static const uint32_t driveTime=AXLE_MS;
static uint32_t stripeMs, approachTime;
static const char *const modes[]={"CALIBRARE","LINIE","DREAPTA","STANGA","180","LABIRINT"};
static bool SingleTurn(void)
{
    return ROBOT_MODE==MODE_TURN_RIGHT || ROBOT_MODE==MODE_TURN_LEFT || ROBOT_MODE==MODE_TURN_180;
}
static uint32_t minCapture, firstTouch, alignAt, extraMs, armLast;
static unsigned corrections;
static int pivotSign, adjustSign;
static bool adjusting, pulseOn, nearBlind;
static bool earlyBrake;
static uint32_t earlyBrakeAt;
static bool approaching, sawOrigin, trim90, pushing90;
static uint32_t pushAt;
static unsigned centerPushes;
static bool sawS03, frontKnown, checkBlind;
static int frontSide;
static uint32_t lastOrigin;
static float lastRejoin;
static unsigned skipped, forwardChecks, rejectedArms;
static uint8_t sampleRaw;

static uint32_t approachAt, alignSeen;
static unsigned stopCode;
static uint32_t stoppedAtMs;
static uint32_t endWhiteAt;
static uint8_t previousBand;
static int lastSide;
static uint32_t durationArm[2];
static uint32_t lastCapture;
static uint32_t pivotBudget;

static bool locked, pendingMove;
static unsigned maxPeriod;
static uint32_t previousControl;
static Phase stoppedAt;
static uint8_t stoppedMask;
typedef struct { bool active; uint32_t since, last; } Duration;
static Duration nearGap, aligned, leftArm, rightArm, pad, front, blank, cleared, captured;
static bool Stable(Duration *d, bool match, uint32_t now, uint32_t duration)
{
    if (!match) { d->active=false; return false; }
    if (!d->active || now-d->last>MAX_SAMPLE_GAP_MS) {
        d->active=true;
        d->since=now;
    }
    d->last=now;
    return now-d->since>=duration;
}

static void Stop(const char *msg)
{
    Drive(0,0);
    stoppedAt=phase;
    stoppedAtMs=ms;
    stopCode=phase==PIVOT?(adjusting?2U:1U):phase==RECOVER?3U:4U;
    if (phase==VERIFY_FRONT) stopCode=5U;
    stoppedMask=line;
    reason=msg;
    phase=HALTED;
}

/* O singura plecare asistata dupa oprire. Anulam impulsul imediat
 * ce dispare reperul central, inclusiv daca filtrul mai pastreaza
 * negru de la esantioanele anterioare. */
static bool departing;
static uint32_t departAt;
static unsigned starts, rejoined, exitChecks, blindReturns;
static bool LiveCenter(void)
{
    return (sampleRaw & line & 0x18U) && Count(Track())<=FOLLOW_WIDTH &&
           Centered(TURN_TOL);
}
static bool Departure(uint32_t now)
{
    unsigned t=now-departAt;
    if (!departing || t>=DEPART_MS || !LiveCenter()) {
        departing=false;
        return false;
    }
    Output(DEPART_PWM,DEPART_PWM,MAX_SPEED,DEPART_MS-t+2U);
    return true;
}
static bool StartOnLine(uint32_t now)
{
    if (!LiveCenter() || !wheelL.stopped || !wheelR.stopped ||
        now-wheelL.offAt<=REVERSE_GUARD || now-wheelR.offAt<=REVERSE_GUARD)
        return false;
    departing=true;
    departAt=now;
    ++starts;
    return Departure(now);
}
static bool JustTurned(uint32_t now)
{
    return visits && logbook[visits-1].move!=F && now-lastVisit<=EXIT_BLIND_MS;
}

static void ResumeLine(uint32_t now)
{
    checkBlind=departing=false;
    direction=lastSide=0;
    previousBand=line;
    nearBlind=BlindSide()!=0;
    lastSeen=now;
    aligned.active=false;
    captured.active=false;
    ResetPID();
    phase=TRACKING;
}

static void Commit(uint32_t now)
{
    if (visits>=MAX_VISITS) { Stop("JURNAL PLIN"); return; }
    if (pending.move!=F) {
        pending.pivot=now-stateAt;
        pending.firstHit=firstTouch-stateAt;
        pending.corrections=corrections;
    }
    logbook[visits]=pending;
    rawPath[visits++]=letter[pending.move];
    rawPath[visits]=0;
    pendingMove=false;
    lastVisit=now;
    if (SingleTurn()) { Stop("TEST VIRAJ OK"); return; }
    locked=true;
    ResumeLine(now);
    if (pending.move!=F) {
        direction=BlindSide();
        if (!direction) direction=-pivotSign;
        dirAt=now;
    }
    if (!StartOnLine(now)) Drive(MIN_BASE,MIN_BASE);
}

static unsigned Pick(unsigned exits)
{
    if (exits&BITDIR(D)) return D;
    if (exits&BITDIR(F)) return F;
    if (exits&BITDIR(S)) return S;
    return B;
}

static void Decide(uint32_t now)
{
    if (visits>=MAX_VISITS) { Stop("JURNAL PLIN"); return; }
    unsigned move=Pick(pending.exits);
    if (ROBOT_MODE==MODE_TURN_LEFT || ROBOT_MODE==MODE_TURN_RIGHT) {
        move=ROBOT_MODE==MODE_TURN_LEFT?S:D;
        if (!(pending.exits & BITDIR(move))) { Stop("RAMURA CERUTA LIPSESTE"); return; }
    }
    pending.move=(uint8_t)move;
    pendingMove=true;
    if (pending.move==F) { Commit(now); return; }
    phase=SETTLE;
    stateAt=now;
    Drive(0,0); /* ambele roti in repaus inainte de a inversa una */
}

/* Nu dam cuplu unei singure roti daca cealalta inca nu poate
 * schimba sensul. Ambele comenzi ajung in aceeasi perioada PWM. */
static bool NeedsPause(const Wheel *w, int sign, uint32_t now)
{
    return w->sign && w->sign!=sign &&
           (!w->stopped || now-w->offAt<=REVERSE_GUARD);
}
/* Aplica aceeasi fereastra de impuls ambelor roti. Nu schimba
 * virajele la 90, mersul normal sau corectiile in sens invers. */
static void PivotOutput(int sign, float pwm, uint32_t ttl, bool kick)
{
    float left=sign*pwm, right=-left;
    if (phase==PIVOT && pendingMove && pending.move==B && sign>0) {
        if (kick) left=BACK_L_KICK_PWM;
        else right=-Clamp(pwm+BACK_R_ADD_PWM,0,MAX_SPEED);
    }
    Output(left,right,MAX_SPEED,ttl);
}

static void SpinPair(int sign, float pwm, uint32_t now)
{
    if (NeedsPause(&wheelL,sign,now) || NeedsPause(&wheelR,-sign,now)) {
        Drive(0,0);
        return;
    }
    PivotOutput(sign,pwm,WATCHDOG_MS,false);
}

static bool leftOld;
static unsigned assists, edgeExtensions;
static bool extraEdge;
static uint32_t extraSince;
static uint32_t maskAt, burstAt, burstLast;
static int burstSign;
static uint8_t recentMask;
static Phase burstPhase;
static void TrackSpin(uint32_t now)
{
    if (phase!=burstPhase) {
        burstPhase=phase;
        burstSign=0;
        maskAt=now;
    }
    if (line!=recentMask) {
        recentMask=line;
        maskAt=now;
    }
}

/* Pentru motor oprit, 22-34% continuu poate sa nu produca miscare.
 * Impulsuri pe perechea de roti, cu fronturi la multipli de 2 ms.
 * Citirea barei si oprirea la centru raman la 1 ms inclusiv in impuls.
 */
static float PivotPower(int sign, float mean, uint32_t now)
{
    if (NeedsPause(&wheelL,sign,now) || NeedsPause(&wheelR,-sign,now)) {
        Drive(0,0);
        burstSign=0;
        return 0;
    }
    if (mean>=SPIN_PULSE_PWM) {
        burstSign=0;
        SpinPair(sign,mean,now);
        return (request1 && request2)?mean:0;
    }
    if (sign!=burstSign || now-burstLast>MAX_SAMPLE_GAP_MS) {
        burstSign=sign;
        burstAt=now;
    }
    burstLast=now;
    unsigned dt=(now-burstAt)%SPIN_PERIOD_MS;
    unsigned on=2U*(unsigned)(0.5f+0.5f*SPIN_PERIOD_MS*mean/SPIN_PULSE_PWM);
    if (on<2U) on=2U;
    if (on>SPIN_PERIOD_MS) on=SPIN_PERIOD_MS;
    /* Doar la B, extindem fereastra dreapta pana incepe capturarea.
     * Nu amanam oprirea ceruta de senzori sau SW2. */
    unsigned rightOn=on;
    if (phase==PIVOT && pendingMove && pending.move==B && sign>0 &&
        !adjusting && !approaching && mean>BACK_SLOW_PWM) {
        rightOn+=mean>=BACK_PWM ? BACK_R_EXTRA_MS : (BACK_R_EXTRA_MS>=2U ? 2U : 0U);
        if (rightOn>SPIN_PERIOD_MS) rightOn=SPIN_PERIOD_MS;
    }
    if (dt>=on) {
        if (dt<rightOn) Output(0,-Clamp(SPIN_PULSE_PWM+BACK_R_ADD_PWM,0,MAX_SPEED),
                               MAX_SPEED,rightOn-dt+2U);
        else Drive(0,0);
        return 0;
    }
    /* Albul intre doua brate este normal. Cresterea puterii este
     * rezervata unui reper lateral care ramane pe acelasi senzor. */
    bool boost=line && now-maskAt>=SPIN_RETRY_MS;
    float level=boost?SPIN_RETRY_PWM:SPIN_PULSE_PWM;
    if (boost && dt==0) ++assists;
    if (phase==PIVOT && pendingMove && pending.move==B && sign>0 &&
        !adjusting && !approaching && mean>=BACK_PWM) {
        Output(BACK_L_MAIN_PWM,-Clamp(level+BACK_R_ADD_PWM,0,MAX_SPEED),
               MAX_SPEED,on-dt+2U);
    } else PivotOutput(sign,level,on-dt+2U,false);
    return (request1 && request2)?level:0;
}

/* O singura procedura de aliniere pentru 90 si 180. Intrarea pe
 * centru opreste ambele roti. Nu validam trecerea in viteza de la
 * S03 la S04, chiar daca exista mereu negru pe unul dintre senzori. */
static bool returningEdge, blindActive;
static uint8_t centerShape;
static uint32_t shapeAt;
static int blindSign;

static void BeginAlign(uint32_t now, bool missed)
{
    adjusting=true;
    firstTouch=alignAt=alignSeen=shapeAt=now;
    returningEdge=missed;
    lastSide=-pivotSign;
    centerShape=0;
    blindActive=captured.active=pulseOn=false;
    burstSign=0;
    Drive(0,0);
}

static void Correct(int side, float pwm, uint32_t now)
{
    if (pulseOn && side!=adjustSign) {
        Drive(0,0);
        pulseOn=false;
        alignAt=now;
        return;
    }
    if (now-alignAt<ALIGN_WAIT_MS) { Drive(0,0); return; }
    if (!pulseOn) {
        pulseOn=true;
        ++corrections;
        ++rescans;
        adjustSign=side;
    }
    (void)PivotPower(side,pwm,now);
}

static void Align(uint32_t now)
{
    float p=0;
    bool valid=Position(&p) && Count(Track())<=FOLLOW_WIDTH;
    bool center=valid && Centered(TURN_TOL);
    unsigned wait=pending.move==B?BACK_LOCK_MS:(pending.move==S?LEFT_LOCK_MS:CENTER90_LOCK_MS);
    if (corrections && wait<ALIGN_RESET_MS) wait=ALIGN_RESET_MS;
    /* La limita permitem doar incheierea confirmarii deja incepute.
     * Nicio noua comanda de rotatie in perioada suplimentara. */
    if (now-firstTouch>=ALIGN_BUDGET_MS &&
        (!captured.active || !LiveCenter() || now-captured.last>MAX_SAMPLE_GAP_MS ||
         now-firstTouch>ALIGN_BUDGET_MS+wait)) {
        Stop("ALINIERE EXPIRATA");
        return;
    }
    if (valid) {
        alignSeen=now;
        blindActive=returningEdge=false;
        if (!center) lastSide=p>reference?1:-1;
    }
    if (trim90) {
        bool entry=LiveCenter() && Count(line)==1U && (p-reference)*pivotSign>0;
        if (entry && now-firstTouch<CENTER90_WAIT_MS) { Drive(0,0); return; }
        if (entry && !pushing90 && CENTER90_PUSH_MS>0U) {
            pushing90=true;
            pushAt=now;
            ++centerPushes;
        }
        if (entry && pushing90 && now-pushAt<CENTER90_PUSH_MS) {
            Output(pivotSign*SPIN_PULSE_PWM,-pivotSign*SPIN_PULSE_PWM,
                   MAX_SPEED,CENTER90_PUSH_MS-(now-pushAt)+2U);
            return;
        }
        if (pushing90) alignAt=now;
        trim90=pushing90=false;
        captured.active=false;
    }
    if (center) {
        if (pulseOn) {
            lastSide=-adjustSign;
            alignAt=now;
            pulseOn=false;
        }
        Drive(0,0);
        uint8_t shape=line&0x18U;
        if (!captured.active || shape!=centerShape || now-captured.last>MAX_SAMPLE_GAP_MS) {
            centerShape=shape;
            shapeAt=now;
        }
        unsigned still=pending.move==B?BACK_STILL_MS:CENTER_STILL_MS;
        if (Stable(&captured,LiveCenter(),now,wait) && now-shapeAt>=still)
            Commit(now);
        return;
    }
    captured.active=false;
    if (valid) {
        float pwm=AbsF(p-reference)>=4.0f?ALIGN_FAR_PWM:ALIGN_PWM;
        if (pending.move==B) pwm=BACK_TRIM_PWM;
        Correct(lastSide,pwm,now);
        return;
    }
    /* Liniile multiple nu sunt centru. Pe alb, cautam intai dupa
     * ultima informatie utila si apoi in sens opus. Dupa o margine
     * ratata am avansat deja EDGE_LOST_MS, deci revenirea e mai lunga. */
    uint32_t gap=now-alignSeen;
    if (gap>=ALIGN_BLIND_MS) { Stop("BANDA PIERDUTA IN VIRAJ"); return; }
    if (line || gap<BLANK_HOLD_MS) {
        if (pulseOn) { pulseOn=false; alignAt=now; }
        Drive(0,0);
        return;
    }
    if (!blindActive) {
        blindActive=true;
        ++blindReturns;
        blindSign=lastSide?lastSide:-pivotSign;
    }
    unsigned first=returningEdge?EDGE_RETURN_MS:FIRST_SWEEP_MS;
    int side=gap<BLANK_HOLD_MS+first?blindSign:-blindSign;
    Correct(side,ALIGN_PWM,now);
}

/* Duratele minime doar exclud banda de intrare. Senzorii decid
 * oprirea. Profilurile nu depind de istoria celorlalte manevre. */
typedef struct {
    unsigned settle, minimum, limit, kick, brake, coast;
    float start, cruise, approach, fine;
    bool reverse;
} TurnProfile;
static void RunTurn(uint32_t now, const TurnProfile *cfg)
{
    bool back=cfg->reverse;
    if (phase==SETTLE) {
        /* Nu porni un B daca linia a revenit intre confirmarea albului
         * si rotire. Reconfirmam separat, fara sa memoram B. */
        float edge;
        if (back && !pending.advance && line && Count(Track())<=FOLLOW_WIDTH && Position(&edge)) {
            pendingMove=false;
            phase=RECOVER;
            lastSeen=now;
            direction=edge>reference?1:-1;
            captured.active=false;
            Drive(0,0);
            return;
        }
        if (now-stateAt<cfg->settle) { Drive(0,0); return; }
        phase=PIVOT;
        extraEdge=false;
        burstSign=0;
        maskAt=now;
        recentMask=line;
        stateAt=now;
        leftOld=cleared.active=captured.active=adjusting=pulseOn=false;
        earlyBrake=approaching=sawOrigin=trim90=pushing90=false;
        pivotSign=back?BACK_SIGN:(pending.move==D?1:-1);
        corrections=0;
        lastSide=0;
        lastCapture=lastOrigin=now-APPROACH_HOLD_MS-1U;
        minCapture=cfg->minimum;
        pivotBudget=cfg->limit;
    }
    uint32_t t=now-stateAt;
    /* Daca negrul reapare chiar la inceputul pivotului langa S02,
     * era posibil un gol al barei. Nu memoram o intoarcere falsa. */
    if (back && nearBlind && !pending.advance && t<45U && Centered(TURN_TOL)
        && Count(Track())<=FOLLOW_WIDTH) {
        pendingMove=false;
        ++bridges;
        Drive(0,0);
        phase=RECOVER;
        lastSeen=now;
        captured.active=false;
        return;
    }
    if (adjusting) {
        Align(now); return;
    }
    if (Stable(&cleared, !(line&0x18U), now, TURN_CLEAR_MS)) leftOld=true;
    if (back && t<minCapture && (line&0x18U)) leftOld=false;
    bool ready=leftOld && t>=minCapture;
    float p;
    bool narrow=ready && Position(&p) && Count(Track())<=FOLLOW_WIDTH;
    if (narrow && p*pivotSign>TURN_TOL) {
        if (!approaching) {
            approaching=true;
            approachAt=now;
        }
        lastOrigin=now;
        sawOrigin=true;
    }
    /* Daca un esantion central lipseste, trecerea dinspre exterior
     * spre partea opusa cere revenire, nu inca o rotatie completa. */
    bool crossed=narrow && sawOrigin && p*pivotSign < -TURN_TOL &&
                 now-lastOrigin<=APPROACH_HOLD_MS;
    if (narrow && (Centered(TURN_TOL) || crossed)) {
        trim90=pending.move==D && !crossed && Count(line)==1U && p*pivotSign>0;
        BeginAlign(now,false);
        Align(now);
        return;
    }
    /* Daca am vazut banda intrand si apoi doar alb, lasam timp
     * golului S02. Dupa aceea cautam invers local, fara inca un tur.
     * Align limiteaza cautarea fara reper si nu memoreaza un esec. */
    if (approaching && !line && now-lastOrigin>=EDGE_LOST_MS) {
        BeginAlign(now,true);
        return;
    }
    /* Doar o margine recenta poate prelungi o data cautarea. */
    if (t>=pivotBudget) {
        if (!extraEdge && approaching && now-lastOrigin<EDGE_LOST_MS) {
            extraSince=now;
            extraEdge=true;
            ++edgeExtensions;
        }
        if (!extraEdge || now-extraSince>=FINISH_EDGE_MS) {
            Stop(extraEdge?"MARGINE FARA CENTRU":"PIVOT EXPIRAT");
            return;
        }
    }
    /* Perioada comuna, cu extensie dreapta doar la B. Watchdog-ul limiteaza separat durata impulsului. */
    unsigned kick=cfg->kick;
    if (t<kick) {
        float pwm=cfg->start;
        PivotOutput(pivotSign,pwm,kick-t+2U,true);
        return;
    }
    /* Incetinim si daca senzorul defect intrerupe apropierea. */
    /* La B prima citire bruta pe partea de intrare poate taia PWM.
     * Un semnal fals produce doar o pauza scurta, o singura data.
     * Confirmarea directiei ramane pe citirile filtrate. */
    if (back && leftOld && t>=cfg->brake && !approaching) {
        uint8_t edge=(pivotSign>0)==(FLIP_STEERING!=0)?0x07U:0xE0U;
        if (!earlyBrake && (sampleRaw & SENSOR_MASK & edge)) {
            earlyBrake=true;
            earlyBrakeAt=now;
        }
        if (earlyBrake && now-earlyBrakeAt<12U) {
            Drive(0,0);
            return;
        }
    }
    if (narrow) lastCapture=now;
    if (approaching && now-approachAt<cfg->coast) {
        Drive(0,0);
        return;
    }
    /* Nu reacceleram daca S02 nu vede banda pe ultima portiune. */
    bool slow=ready && (approaching || line || now-lastCapture<APPROACH_HOLD_MS);
    float pwm=slow?cfg->fine:(t>=cfg->brake?cfg->approach:cfg->cruise);
    (void)PivotPower(pivotSign,pwm,now);
}
static void Turn90(uint32_t now)
{
    static const TurnProfile p={TURN_SETTLE_MS, TURN_MIN_MS, TURN_MAX_MS,
        KICK90_MS, BRAKE90_MS, COAST90_MS, KICK90_PWM, PIVOT_PWM,
        PIVOT_APPROACH, FINAL90_PWM, false};
    static const TurnProfile left={TURN_SETTLE_MS, TURN_MIN_MS, TURN_MAX_MS,
        LEFT_KICK_MS, LEFT_BRAKE_MS, LEFT_COAST_MS, KICK90_PWM, LEFT_CRUISE_PWM,
        LEFT_APPROACH_PWM, LEFT_FINAL_PWM, false};
    RunTurn(now,pending.move==S?&left:&p);
}
static void Turn180(uint32_t now)
{
    static const TurnProfile p={BACK_SETTLE_MS, BACK_MIN_MS, BACK_MAX_MS,
        KICK180_MS, BRAKE180_MS, COAST180_MS, KICK180_PWM, BACK_PWM,
        APPROACH180_PWM, BACK_SLOW_PWM, true};
    RunTurn(now,&p);
}

/* Verificam tot drumul dintre margine si senzorul central.
 * Singurele intreruperi admise sunt canalele excluse prin SENSOR_MASK.
 * Bitul 0 nu este neaparat stanga: aplicam aceeasi orientare ca la PID. */
static unsigned Arms(void)
{
    const unsigned low=0x0FU & SENSOR_MASK, high=0xF0U & SENSOR_MASK;
    unsigned arms=0;
    if ((line&low)==low) arms|=BITDIR(FLIP_STEERING?D:S);
    if ((line&high)==high) arms|=BITDIR(FLIP_STEERING?S:D);
    return arms;
}

/* Oprire longitudinala si cautare locala. Nu plecam pe alb si nu
 * declaram o alta ramura doar pentru ca nu am regasit imediat centrul. */
static void VerifyFront(uint32_t now)
{
    uint32_t t=now-stateAt;
    float p;
    bool valid=Position(&p) && Count(Track())<=FOLLOW_WIDTH;
    bool center=valid && Centered(TURN_TOL);
    if (Stable(&captured,LiveCenter(),now,TURN_LOCK_MS)) { Commit(now); return; }
    if (t>=FRONT_VERIFY_MS) { Stop("IESIRE FATA PIERDUTA"); return; }
    if (center || t<=REVERSE_GUARD || (!valid && line)) {
        Drive(0,0);
        return;
    }
    int side=frontSide?frontSide:1;
    if (valid) side=p>reference?1:-1;
    else if (t>=FRONT_SWEEP_MS && t<3U*FRONT_SWEEP_MS) side=-side;
    (void)PivotPower(side,TURN_SLOW_PWM,now);
}

/* Intervalul traversarii bratului este o estimare a vitezei. Il
 * masuram separat pe cele doua parti, ca sa reducem efectul oblicitatii. */
static void Probe(uint32_t now)
{
    unsigned arms=Arms();
    if (phase!=CHECK_NODE) {
        phase=CHECK_NODE;
        stateAt=armLast=now;
        pending=(Visit){.when=now-runAt};
        leftArm.active=rightArm.active=front.active=blank.active=pad.active=false;
        durationArm[0]=durationArm[1]=0;
        nearGap.active=sawS03=frontKnown=false;
        frontSide=0;
        ResetPID();
    }
    for (unsigned j=0;j<2;j++) {
        unsigned bit=j?BITDIR(D):BITDIR(S);
        Duration *arm=j?&rightArm:&leftArm;
        if (Stable(arm,arms&bit,now,ARM_MS)) {
            pending.exits|=bit;
            unsigned width=now-arm->since;
            if (width>durationArm[j]) durationArm[j]=width;
        }
    }
    if (pending.exits && (ROBOT_MODE==MODE_LINE || ROBOT_MODE==MODE_TURN_180)) {
        Stop("NOD DETECTAT"); return;
    }
    if (ROBOT_MODE==MODE_CALIBRATION && pending.exits && now-stateAt>=driveTime) {
        pending.advance=now-stateAt;
        Stop("CALIBRARE - VERIFICA AXUL"); return;
    }
    if (arms) armLast=now;
    if (FINISH_IS_PAD && Stable(&pad,line==SENSOR_MASK,now,STOP_WIDE_MS)) {
        Stop(FINISH_IS_PAD?"SOSIRE":"NEGRU LAT - POSIBILA SOSIRE"); return;
    }
    uint32_t t=now-stateAt;
    if (!arms && !pending.exits) {
        /* Pastram apropierea centrata daca impulsul a fost chiar
         * inaintea fundaturii. Nu avansam orb pe un semnal ambiguu. */
        ++rejectedArms;
        phase=TRACKING;
        captured.active=false;
        if (!line && aligned.active && lastSeen-aligned.since>=APPROACH_MS) {
            phase=CHECK_END;
            checkBlind=false;
            approachTime=lastSeen-lastVisit;
            endWhiteAt=now;
            Drive(0,0);
        } else if (line && !Centered(CENTER_TOL)) Drive(0,0);
        else Drive(MIN_BASE,MIN_BASE);
        return;
    }
    bool narrow=!arms && Centered(CENTER_TOL) && Count(Track())<=FOLLOW_WIDTH;
    bool straight=Stable(&front,narrow,now,EXIT_MS);
    bool empty=Stable(&blank,line==0,now,EXIT_MS);
    /* O continuare confirmata nu dispare din jurnal cand banda
     * intra sub S02. Dupa tranzitia S03 -> S01 cerem din nou
     * o citire stabila, la distanta de bara transversala. */
    if (arms) {
        nearGap.active=sawS03=false;
        if (!frontKnown) frontSide=0;
    }
    if (!arms && line) {
        float sidePos;
        if (Count(Track())<=FOLLOW_WIDTH && Position(&sidePos) &&
            AbsF(sidePos-reference)>0.6f) frontSide=sidePos>reference?1:-1;
    }
    if (line==0x08U && now-armLast>=4U) sawS03=true;
    bool acrossGap=Stable(&nearGap,(sawS03 || now-armLast>2U*EXIT_MS) && line==0x02U,now,EXIT_MS);
    if (acrossGap || (straight && now-front.since>=2U*EXIT_MS)) frontKnown=true;
    /* La un nod S+F, o pierdere temporara nu transforma F in S.
     * Daca preferam D, pastram si F in jurnal. Daca preferam F,
     * confirmam efectiv banda inainte de a memora decizia. */
    bool liveFront=straight;
    if (frontKnown && !arms) straight=true;
    if (!pending.width && !arms && now-armLast>=EXIT_MS) {
        unsigned w=durationArm[0]+durationArm[1];
        if (durationArm[0] && durationArm[1]) w/=2U;
        pending.width=w;
        if (w>=14U && w<STOP_WIDE_MS &&
            (!stripeMs || (w*10U>=stripeMs*6U && w*10U<=stripeMs*16U))) {
            stripeMs=stripeMs?(2U*stripeMs+w+1U)/3U:w;
        }
    }
    if (FINISH_IS_PAD && !frontKnown && empty && stripeMs && pending.exits==(BITDIR(S)|BITDIR(D)) &&
        pending.width>=MARK_RATIO*stripeMs) {
        Stop(FINISH_IS_PAD?"SOSIRE":"BARA LATA - POSIBILA SOSIRE"); return;
    }
    /* Niciun impuls pe o simpla pata. Cerem iesire laterala validata
     * si fie linie, fie alb stabil dupa traversarea bratului. Daca
     * alegerea e F nu schimbam nici viteza, nici momentul deciziei. */
    /* La prioritate dreapta, o ramura D confirmata decide virajul.
     * Oprim avansul chiar daca inca verificam continuarea in fata.
     * Pivotul incepe numai dupa clasificare si pauza de stabilizare.
     * Nu oprim la primul senzor lateral: axul este in spatele barei. */
    uint32_t lead=0;
    if (ROBOT_MODE==MODE_TURN_LEFT && (pending.exits & BITDIR(S))) lead=LEFT_LEAD_MS;
    else if (pending.width && (pending.exits & BITDIR(D))) lead=RIGHT_LEAD_MS;
    else if (pending.width && (pending.exits & BITDIR(S)) && empty && !straight)
        lead=LEFT_LEAD_MS;
    if (lead>driveTime/3U) lead=driveTime/3U;
    uint32_t startTurn=ROBOT_MODE==MODE_CALIBRATION?driveTime:driveTime-lead;
    if (t>=startTurn && pending.exits && (straight || empty)) {
        if (straight) pending.exits|=BITDIR(F);
        pending.advance=t;
        if (ROBOT_MODE==MODE_MAZE && Pick(pending.exits)==F && !liveFront) {
            if (visits>=MAX_VISITS) { Stop("JURNAL PLIN"); return; }
            pending.move=F;
            pendingMove=true;
            phase=VERIFY_FRONT;
            stateAt=now;
            captured.active=false;
            ++forwardChecks;
            Drive(0,0);
            return;
        }
        Decide(now); return;
    }
    if (t>=driveTime+PROBE_GRACE_MS) {
        /* A lateral branch is already confirmed; decide from it instead of
         * leaving both motors stopped because the front check was ambiguous. */
        if (pending.exits) {
            if (straight) pending.exits |= BITDIR(F);
            Decide(now);
        } else Stop("IESIRE NECLARA");
        return;
    }
    if (t>=startTurn) { Drive(0,0); return; }
    /* Dupa trecerea barei transversale pastram directia cu corectii limitate. */
    float p;
    if (sawS03 && !line && blank.active && now-blank.since<80U) {
        float toward=FLIP_STEERING?5.0f:-5.0f;
        Drive(NODE_PWM+toward,NODE_PWM-toward);
    } else if (!arms && Position(&p) && Count(Track())<=FOLLOW_WIDTH) {
        float correction=Clamp(3.0f*p,-8.0f,8.0f);
        Drive(NODE_PWM+correction,NODE_PWM-correction);
    } else Drive(NODE_PWM,NODE_PWM);
}

/* Daca drumul de la ultima ramificatie e scurt, la 180 grade bara
 * poate cadea peste nodul precedent. Aducem axul ceva mai aproape de
 * capatul benzii. Nu avansam in timpul rotatiei. */
static void Extend(uint32_t now)
{
    /* S03 -> alb -> S01 e compatibil cu trecerea pe sub S02 lipsa.
     * Oprim avansul si cerem confirmare inainte de a reveni la PID. */
    if (nearBlind && ((previousBand==0x08U && line==0x02U) ||
                      (previousBand==0x02U && line==0x08U))) {
        phase=RECOVER;
        lastSeen=now;
        direction=FLIP_STEERING?1:-1;
        captured.active=false;
        Drive(0,0);
        return;
    }
    float pos;
    if (line && now-stateAt<=30U && Count(Track())<=FOLLOW_WIDTH && Position(&pos)) {
        ++bridges;
        phase=RECOVER;
        lastSeen=now;
        direction=pos>reference?1:-1;
        captured.active=false;
        Drive(0,0);
        return;
    }
    if (line) {
        /* Nu traversam in orb o alta banda. */
        Stop("BANDA IN FATA LA CAPAT"); return;
    }
    if (now-stateAt>=extraMs) { Decide(now); return; }
    Drive(NODE_PWM,NODE_PWM);
}

static void BeginBack(uint32_t now)
{
    if (ROBOT_MODE!=MODE_MAZE && ROBOT_MODE!=MODE_TURN_180) {
        Stop("CAPAT FARA VIRAJ"); return;
    }
    pending=(Visit){.when=lastSeen-runAt};
    unsigned need=(driveTime+ROLL_MS)*135U/100U+90U;
    extraMs=0;
    if (SHORT_BRANCH && stripeMs && visits && logbook[visits-1].move!=B && approachTime<need) {
        unsigned limit=(unsigned)((driveTime+ROLL_MS)*EXTRA_FRACTION);
        if (limit>EXTRA_LIMIT_MS) limit=EXTRA_LIMIT_MS;
        extraMs=need-approachTime;
        if (extraMs>limit) extraMs=limit;
    }
    pending.advance=extraMs;
    if (extraMs>0) { stateAt=now; phase=EXTEND; Extend(now); }
    else Decide(now);
}

static void LostLine(uint32_t now)
{
    uint32_t gap=now-lastSeen;
    if (gap>=SEARCH_MS) { Stop("LINIE PIERDUTA"); return; }
    float p;
    if (Arms() && (!locked || now-lastVisit>=REARM_MS)) {
        locked=false; Probe(now); return;
    }
    if (Count(Track())<=FOLLOW_WIDTH && Position(&p) && !Arms()) {
        if (captured.active && AbsF(p-lastRejoin)>REJOIN_JUMP)
            captured.active=false;
        lastRejoin=p;
        /* Daca intre doua citiri de alb apare S01 dupa S03,
         * am trecut de senzorul mascat. Nu ramane o fundatura
         * chiar daca S01 a aparut prea scurt pentru reluarea PID. */
        if (phase==CHECK_END && nearBlind && previousBand==0x08U &&
            (line&0x02U) && gap<=EXIT_WHITE_MS) {
            phase=RECOVER;
            direction=FLIP_STEERING?1:-1;
            checkBlind=false;
            captured.active=false;
        }
        bool checking=phase==CHECK_END;
        if (checking) { endWhiteAt=now; checkBlind=false; }
        unsigned confirm=checking?7U:(FIND_CYCLES-1U);
        /* Nu repornim doar pe o roata in timpul protectiei la inversare. */
        if ((wheelL.sign<0 || wheelR.sign<0) && confirm<REJOIN_MS) confirm=REJOIN_MS;
        if (Stable(&captured,true,now,confirm) && (sampleRaw&line)) {
            ++recoveries;
            if (gap<END_WHITE_MS) ++bridges;
            bool afterTurn=JustTurned(now);
            ResumeLine(now);
            if (afterTurn) ++rejoined;
            if (!StartOnLine(now)) UpdatePID(p,now);
        } else Drive(0,0);
        return;
    }
    captured.active=false;
    if (line) { phase=RECOVER; Drive(0,0); return; }
    if (phase==CHECK_END) {
        /* Dupa un viraj, S03 -> alb poate fi trecerea pe sub S02.
         * Cautam pe loc inainte sa avansam sau sa inscriem B. */
        if (checkBlind) {
            unsigned start=REVERSE_GUARD+3U;
            if (gap<start) { Drive(0,0); return; }
            if (gap<start+BLIND_PULSE_MS) {
                (void)PivotPower(FLIP_STEERING?1:-1,ALIGN_PWM,now);
                return;
            }
            Drive(0,0);
            if (gap<start+BLIND_PULSE_MS+BLIND_SETTLE_MS) return;
        }
        if (gap<=GAP_BRIDGE_MS) { Drive(MIN_BASE,MIN_BASE); return; }
        Drive(0,0);
        /* Folosim momentul disparitiei, altfel protectia s-ar putea
         * scurta chiar in timpul asteptarii. Nu ignoram un nod real. */
        unsigned whiteTime=JustTurned(lastSeen)?EXIT_WHITE_MS:END_WHITE_MS;
        if (now-endWhiteAt>=whiteTime) BeginBack(now);
        return;
    }
    if (gap<=SEARCH_PAUSE_MS) { Drive(0,0); return; }
    /* Cautare locala in doua sensuri inainte de o rotatie mare. */
    int side=direction?direction:1;
    unsigned split=direction?115U:85U;
    if (gap>=split && gap<3U*split) side=-side;
    /* Ultima incercare: oprire, apoi cautare scurta spre reper. */
    if (gap>=3U*split && gap<3U*split+SEARCH_PAUSE_MS) { Drive(0,0); return; }
    (void)PivotPower(side,TURN_SLOW_PWM,now);
}

static void Follow(uint32_t now)
{
    if (locked && now-lastVisit>=REARM_MS) locked=false;
    if (!locked && Arms()) { departing=false; Probe(now); return; }
    float pos;
    if (!Position(&pos)) {
        bool end=!locked && !line && aligned.active && lastSeen-aligned.since>=APPROACH_MS;
        phase=end?CHECK_END:RECOVER;
        if (end && JustTurned(lastSeen)) ++exitChecks;
        checkBlind=end && nearBlind && previousBand==0x08U && JustTurned(lastSeen);
        departing=false;
        endWhiteAt=lastSeen;
        approachTime=lastSeen-lastVisit;
        if (now-dirAt>DIR_MEMORY_MS) direction=0;
        captured.active=false;
        ResetPID();
        LostLine(now); return;
    }
    lastSeen=now;
    previousBand=line;
    nearBlind=BlindSide()!=0;
    Stable(&aligned,Centered(2.35f) && Count(Track())<=FOLLOW_WIDTH,now,APPROACH_MS);
    int side=BlindSide();
    float delta=pos-reference;
    if (side && delta*side>=0) { direction=side; dirAt=now; }
    else if (AbsF(delta)>=DIR_ERROR) { direction=delta>0?1:-1; dirAt=now; }
    if (!Departure(now)) UpdatePID(pos,now);
}
static void BenchRight(uint32_t now, bool down)
{
    static bool armed, started;
    static uint32_t since;
    if (phase==HALTED) return;
    if (timedOut || TEST_ONLY) { Stop("TEST BLOCAT"); return; }
    if (!down) {
        Drive(0,0);
        if (started) { Stop("TEST DREAPTA ELIBERAT"); return; }
        armed=true;
        since=now;
        return;
    }
    if (!armed || (!started && now-since<DEBOUNCE_MS)) return;
    if (!started) { started=true; since=now; }
    uint32_t t=now-since;
    if (t>=500U) { Stop("TEST DREAPTA GATA"); return; }
    Output(0,-MAX_SPEED,MAX_SPEED,500U-t<WATCHDOG_MS?500U-t:WATCHDOG_MS);
}
static void Control(uint32_t now, bool down, uint8_t raw)
{
    if (BENCH_RIGHT) { BenchRight(now,down); return; }
    sampleRaw=raw;
    Filter(raw);
    if (phase==HALTED) return;
    if (timedOut) { Stop("WATCHDOG"); return; }
    if (down) { Stop(phase==WAIT_START?"START ANULAT":"STOP SW2"); stopCode=0; return; }
    if (TEST_ONLY) return;
    if (phase==WAIT_START) {
        bool centered=Stable(&aligned,Centered(TURN_TOL) && Count(Track())<=FOLLOW_WIDTH,now,START_CENTER_MS);
        if (now<START_DELAY_MS || !centered) return;
        runAt=previousControl=now;
        maxPeriod=0;
        ResumeLine(now);
    }
    uint32_t elapsed=now-previousControl;
    previousControl=now;
    if (elapsed>maxPeriod) maxPeriod=elapsed;
    if (elapsed>CONTROL_MS) skipped+=elapsed-CONTROL_MS;
    if (elapsed>=WATCHDOG_MS) { Stop("CONTROL INTARZIAT"); return; }
    if (now-runAt>=RUN_LIMIT_MS) { Stop("LIMITA TIMP"); return; }
    TrackSpin(now);
    switch (phase) {
    case TRACKING: Follow(now); break;
    case CHECK_NODE: Probe(now); break;
    case CHECK_END: case RECOVER: LostLine(now); break;
    case SETTLE: case PIVOT:
        if (pending.move==B) Turn180(now); else Turn90(now);
        break;
    case EXTEND: Extend(now); break;
    case VERIFY_FRONT: VerifyFront(now); break;
    default: Stop("STARE INVALIDA"); break;
    }
}

/* Nu scriem pe serial in timpul cursei. La oprire afisam ultimele
 * schimbari de stare sau masca, inclusiv PWM semnat in miimi. */
static const char *const phaseNames[]={
    "START","LINIE","NOD","CAPAT","CAUTARE","PAUZA","PIVOT","STOP","POZITIONARE","VERIF_F"
};
typedef struct {
    uint32_t at;
    int16_t l,r;
    uint8_t raw,filtered;
    Phase state;
} TraceEntry;
static TraceEntry trace[TRACE_SIZE];
static uint32_t traceCount;
static void Trace(uint32_t now)
{
    if (traceCount) {
        const TraceEntry *last=&trace[(traceCount-1U)%TRACE_SIZE];
        if (last->state==phase && last->filtered==line && now-last->at<60U) return;
    }
    int16_t a=request1, b=request2;
    trace[traceCount++%TRACE_SIZE]=(TraceEntry){now,M1_IS_LEFT?a:b,M1_IS_LEFT?b:a,
                                                sampleRaw,line,phase};
}
static void DumpTrace(void)
{
    PRINTF("Cicluri ratate=%d | impulsuri respinse=%d | verificari F=%d | impulsuri centru=%d | ajutor=%d\r\n",
           (int)skipped,(int)rejectedArms,(int)forwardChecks,(int)centerPushes,(int)assists);
    uint32_t start=traceCount>TRACE_SIZE?traceCount-TRACE_SIZE:0U;
    for (uint32_t j=start;j<traceCount;j++) {
        const TraceEntry *v=&trace[j%TRACE_SIZE];
        char raw[9],bits[9];
        for (unsigned i=0;i<8;i++) {
            raw[i]=(char)('0'+((v->raw>>i)&1U));
            bits[i]=(SENSOR_MASK&(1U<<i))?(char)('0'+((v->filtered>>i)&1U)):'X';
        }
        raw[8]=bits[8]=0;
        PRINTF("-%dms %s %s>%s PWM/1000 S=%d D=%d\r\n",
               (int)(stoppedAtMs-v->at),phaseNames[v->state],raw,bits,(int)v->l,(int)v->r);
    }
}

static void PrintPath(const char *path)
{
    /* Nu presupunem ca bufferul PRINTF poate tine toata ruta. */
    for (unsigned i=0;path[i];i++) PRINTF("%c",path[i]);
    PRINTF("\r\n");
}
static void Dump(void)
{
    PRINTF("\r\nMAZE16 | %s | vizite=%d | recuperari=%d\r\n",reason,(int)visits,(int)recoveries);
    PRINTF("Reporniri=%d | cautari in viraj=%d | alb dupa viraj=%d | reluari=%d | impulsuri expirate=%d\r\n",
           (int)starts,(int)blindReturns,(int)exitChecks,(int)rejoined,(int)pulseCuts);
    PRINTF("MOD=%s | AXLE_MS=%d\r\n",modes[ROBOT_MODE],(int)driveTime);
    DumpTrace();
    char bits[9];
    for (unsigned i=0;i<8;i++) bits[i]=(SENSOR_MASK&(1U<<i))?'0'+((stoppedMask>>i)&1U):'X';
    bits[8]=0;
    PRINTF("Faza=%s | banda=%s | control max=%d ms\r\n",phaseNames[stoppedAt],bits,(int)maxPeriod);
    PRINTF("banda=%d ms ax=%d ms avans=%d goluri=%d corectii=%d\r\n",
           (int)stripeMs,(int)driveTime,(int)pending.advance,(int)bridges,(int)rescans);
    if (stoppedAt==PIVOT) {
        PRINTF("VIRAJ %c | timp=%d ms | margine=%d | centru sau depasire=%d | rezerva=%d\r\n",
               letter[pending.move], (int)(stoppedAtMs-stateAt), (int)approaching, (int)adjusting, (int)extraEdge);
        PRINTF("min_ms=%d limita_ms=%d ajustari=%d\r\n",
                       (int)minCapture,(int)pivotBudget,(int)corrections);
    }
    PRINTF("Prelungiri la margine=%d\r\n",(int)edgeExtensions);
    PRINTF("BRUT="); PrintPath(rawPath);
    if (Preview()) { PRINTF("REDUS PROVIZORIU="); PrintPath(reduced); }
    else PRINTF("REDUCERE RESPINSA: iesiri incompatibile la revenire.\r\n");
    if (pendingMove) PRINTF("NECONFIRMAT=%c (omis)\r\n",letter[pending.move]);
    for (unsigned i=0;i<visits;i++) {
        const Visit *v=&logbook[i];
        PRINTF("#%d t=%d ms | %c%c%c -> %c | brat=%d avans=%d pivot=%d centru=%d ajust=%d\r\n",
            (int)i+1,(int)v->when,v->exits&BITDIR(S)?'S':'-',v->exits&BITDIR(F)?'F':'-',
            v->exits&BITDIR(D)?'D':'-',letter[v->move],(int)v->width,(int)v->advance,(int)v->pivot,(int)v->firstHit,(int)v->corrections);
    }
    /* Ultimul rand ramane la vedere si dupa un jurnal lung. */
    PRINTF("SW2 = reafisare. RESET = sterge si rearmeaza.\r\n");
    PRINTF("STOP | %s | faza=%s | ultima=%c | in curs=%c | ms de la ultima=%d\r\n",
           reason,phaseNames[stoppedAt],visits?rawPath[visits-1]:'-',
           pendingMove?letter[pending.move]:'-',visits?(int)(stoppedAtMs-lastVisit):-1);
}

int main(void)
{
    BOARD_InitHardware();
    LED_RED_INIT(1U);
    LED_RED_OFF();
    SysTick->CTRL=0U;
    InitRobot();
    Drive(0,0);
    if (!SettingsOK()) { PRINTF("Configuratie invalida.\r\n"); for (;;) {} }
    PRINTF("MOD=%s | AXLE_MS=%d\r\n",modes[ROBOT_MODE],(int)driveTime);
    if (BENCH_RIGHT) PRINTF("TEST DREAPTA INAPOI | SW2 tinut, max 500 ms | RESET pentru repetare\r\n");
    else PRINTF("MAZE16 | port=%d | FLIP=%d | test=%d | centru si %d ms pana la start | SW2 stop\r\n",
           SENSOR_PORT,FLIP_STEERING,TEST_ONLY,(int)START_DELAY_MS);
    if (SysTick_Config(SystemCoreClock/10000U)!=0U) {
        PRINTF("SysTick error\r\n"); for (;;) {}
    }
    uint32_t previous=0, releasedAt=0, printed=0;
    bool armed=false;
    for (;;) {
        uint32_t now=ms;
        if (previous==now) { __WFI(); continue; }
        previous=now;
        bool down=GPIO_PinRead(BOARD_SW2_GPIO,BOARD_SW2_GPIO_PIN)==0U;
        Phase before=phase;
        Control(now,down,ReadBar(SENSOR_PORT));
        if (before!=HALTED) Trace(now);
        if (phase==HALTED) {
            /* Cod repetat dupa oprire: 1 cautare ramura, 2 aliniere,
             * 3 linie pierduta, 4 alta oprire, 5 iesire fata pierduta. */
            unsigned t=(now-stoppedAtMs)%2000U;
            if (t<stopCode*300U && t%300U<125U) LED_RED_ON();
            else LED_RED_OFF();
            if (before!=HALTED || (down && armed)) { Dump(); armed=false; releasedAt=ms; }
            if (down) releasedAt=ms;
            else if (now-releasedAt>=DEBOUNCE_MS && before==HALTED) armed=true;
        } else if (TEST_ONLY && now-printed>=250U) {
            printed=now;
            char bits[9];
            for (unsigned i=0;i<8;i++) bits[i]=(SENSOR_MASK&(1U<<i))?'0'+((line>>i)&1U):'X';
            bits[8]=0;
            PRINTF("TEST %s | S=%d D=%d centru=%d\r\n",bits,
                   !!(Arms()&BITDIR(S)),!!(Arms()&BITDIR(D)),Centered(TURN_TOL));
        } else if (phase==TRACKING || (now/100U)%2U) LED_RED_ON();
        else LED_RED_OFF();
    }
}
