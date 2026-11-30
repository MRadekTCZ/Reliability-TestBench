#include "ATC.h"

float LossCalc_precise(const GateDriveParams *g, float v, float Im, float fsw){
    float i;
    i = fabsf(Im)*TWO_BY_PI;
    float Pcond, Eon, Eoff, Psw, Ptotal;

    Pcond = g->Ron*Im*Im*ONE_BY_4PI*(PI);

    Eon = v * i * 0.5f * (g->Rg_on * (g->Cgs+g->Cgd) * logf(1.0f / (1.0f - (g->Vplat / g->Ug_on)))- (g->Rg_on * (g->Cgs+g->Cgd) * logf(1.0f / (1.0f - (g->Vth / (g->Ug_on))))) + (g->Rg_on * g->Cgd * (v - g->Ron * i) / ((g->Ug_on) - g->Vplat)));
    Eoff = v * i * 0.5f * ((g->Rg_off * g->Cgd * (v - g->Ron * i) / g->Vplat) + (g->Rg_off * (g->Cgs+g->Cgd) * logf(g->Vplat/g->Vth)));
    Psw = fsw*(Eon+Eoff);
    //Ptotal = (Pcond+Psw*SPWMdutyfactor);
    Ptotal = (Pcond+Psw);
    return Ptotal;
}

/* ============================================================
 * GCMX080A120B2T1P loss lookup tables
 * Switching: Udc = 260 V, Ug = 15/0 V, Rg_on = Rg_off = 20 Ohm.
 * Conduction: Ug_on = 15 V.
 * ============================================================ */
#ifdef GCMX080A
#define ATC_UDC_REF         260.0f
#define ATC_SW_LUT_SIZE     9
#define ATC_RDSON_LUT_SIZE  7

/* Drain current [A] */
static const float Id_LUT[ATC_SW_LUT_SIZE] =
{
    0.0f, 5.0f, 10.0f, 15.0f, 20.0f,
    25.0f, 30.0f, 35.0f, 40.0f
};

/* Switching energies [mJ] */
static const float Eon_LUT[ATC_SW_LUT_SIZE] =
{
    0.000f, 0.070f, 0.180f, 0.350f, 0.590f,
    0.920f, 1.380f, 2.055f, 3.240f
};

static const float Eoff_LUT[ATC_SW_LUT_SIZE] =
{
    0.000f, 0.020f, 0.060f, 0.115f, 0.185f,
    0.265f, 0.357f, 0.461f, 0.575f
};

/* Junction temperature [degC] */
static const float Tj_LUT[ATC_RDSON_LUT_SIZE] =
{
    25.0f, 50.0f, 75.0f, 100.0f, 125.0f, 150.0f, 175.0f
};

/* On-state resistance [mOhm]; 150 and 175 degC extrapolated. */
static const float Rdson_LUT[ATC_RDSON_LUT_SIZE] =
{
    104.1f, 104.3f, 114.2f, 121.9f, 140.1f, 158.3f, 176.5f
};

/* Linear interpolation with endpoint clamping, as in the simulation. */
static float LinearInterpolation(float x,
                                 const float *xLUT,
                                 const float *yLUT,
                                 int size)
{
    int i;
    float k;

    if (x <= xLUT[0])
    {
        return yLUT[0];
    }

    if (x >= xLUT[size - 1])
    {
        return yLUT[size - 1];
    }

    for (i = 0; i < size - 1; i++)
    {
        if (x <= xLUT[i + 1])
        {
            k = (x - xLUT[i]) / (xLUT[i + 1] - xLUT[i]);
            return yLUT[i] + k * (yLUT[i + 1] - yLUT[i]);
        }
    }

    return yLUT[size - 1];
}

/* Return absolute on-state resistance [Ohm] at Ug_on = 15 V. */
static float RdsonLookup(float T)
{
    return LinearInterpolation(T, Tj_LUT, Rdson_LUT,
                               ATC_RDSON_LUT_SIZE) * 0.001f;
}

/* Return turn-on energy [J]. */
static float EonLookup(float Id, float V)
{
    float Eon = LinearInterpolation(fabsf(Id), Id_LUT, Eon_LUT,
                                    ATC_SW_LUT_SIZE);
    return Eon * (V / ATC_UDC_REF) * 0.001f;
}

/* Return turn-off energy [J]. */
static float EoffLookup(float Id, float V)
{
    float Eoff = LinearInterpolation(fabsf(Id), Id_LUT, Eoff_LUT,
                                     ATC_SW_LUT_SIZE);
    return Eoff * (V / ATC_UDC_REF) * 0.001f;
}
#endif

/* Dimensionless resistance multiplier relative to 25 degC.
 * Kept for compatibility with existing callers.
 */
float RdsonTempMultiplier(float T)
{
#ifdef GCMX080A
    return RdsonLookup(T) / (Rdson_LUT[0] * 0.001f);
#else
    float k;

    if (T <= 25.0f)
    {
        k = 1.0f;
    }
    else if (T >= 150.0f)
    {
        k = 1.33f;
    }
    else
    {
        k = 1.0f + (T - 25.0f) * (1.33f - 1.0f) / (150.0f - 25.0f);
    }

    return k;
#endif
}

/* Average loss per MOSFET [W], Im is the phase current amplitude [A]. */
float LossCalc_linear(const GateDriveParams *g, float v, float Im,
                      float fsw, float T)
{
#ifdef GCMX080A
    float Pcond, Eon, Eoff, Psw;
    float idc = fabsf(Im) * TWO_BY_PI; 
    float Ron_T = RdsonLookup(T);

    /* Fixed gate settings of the supplied tables; retain g for API compatibility.
     * Do not apply g->Ron or gate voltage/resistance scaling to these tables.
     */
    (void)g;

    Pcond = Ron_T * fabsf(Im) * fabsf(Im) / 4.0f;
    Eon = EonLookup(idc, v);
    Eoff = EoffLookup(idc, v);
    Psw = fsw * (Eon + Eoff);

    return Pcond + Psw;
#else
    float Pcond, Eon, Eoff, Psw, Ptotal;
    float idc = fabsf(Im) * TWO_BY_PI;
    float Ron_T =  g->Ron * RdsonTempMultiplier(T);
    Pcond = Ron_T*Im*Im/4.0f; //*2 for back2back with high inductance, current flows during both sinewaves
    #ifdef GCMX020A
    Eon = (0.01375f + 0.00158333f * g->Rg_on)*idc*v/600.0f/1000.0f;//    2; // *2 - just for test
    #endif
    Eoff = 0.0f;
    Psw = fsw*(Eon+Eoff);
    //Ptotal = (Pcond+Psw*SPWMdutyfactor);
    Ptotal = (Pcond+Psw);
    return Ptotal;
#endif
}


void GateDriveParams_init(GateDriveParams *g)
{
    #ifdef GCMX020A
    g->Ron     = 0.0195f;
    g->Rg_on   = (3.9f + 15.0f);
    g->Rg_off  = 3.9f;
    g->Ug_on   = 15.0f;
    g->Ug_off  = -5.0f;
    g->Ug      = 20.0f;
    g->Qg      = 235e-9f;
    g->Cgd     = 0.22e-9f;
    g->Cgs 		= 6.18e-9f;
    g->Vplat   = 4.32;
    g->Vth     = 3.6f;
    #endif
    #ifdef GCMX080A
    g->Ron     = 0.1f;
    g->Rg_on   = (0.0f + 15.0f);
    g->Rg_off  = 3.9f;
    g->Ug_on   = 15.0f;
    g->Ug_off  = -5.0f;
    g->Ug      = 20.0f;
    g->Qg      = 235e-9f;
    g->Cgd     = 0.22e-9f;
    g->Cgs 		= 6.18e-9f;
    g->Vplat   = 4.32;
    g->Vth     = 3.6f;
    #endif
    #ifdef FS01MR08
    g->Ron     = 0.00165f;
    g->Rg_on   = 10.5f;
    g->Rg_off  = 4.2f;
    g->Ug_on   = 18.0f;
    g->Ug_off  = -5.0f;
    g->Ug      = 23.0f;
    g->Qg      = 1.48e-6f;
    g->Cgd     = 0.25e-9f;
    g->Cgs 		= 40.15e-9f;
    g->Vplat   = 6.24;
    g->Vth     = 3.9f;
    #endif
}


void Thermal_Init(ThermalState *state,
                  const ThermalModel *model,
                  float Tambient,
                  float Ts)
{
    float tau1 = model->Rth1 * model->Cth1;
    float tau2 = model->Rth2 * model->Cth2;
    float tau3 = model->Rth3 * model->Cth3;
    float tau4 = model->Rth4 * model->Cth4;

    state->y1 = 0.0f;
    state->y2 = 0.0f;
    state->y3 = 0.0f;
    state->y4 = 0.0f;

    state->p.a1 = tau1 / (tau1 + Ts);
    state->p.b1 = (model->Rth1 * Ts) / (tau1 + Ts);

    state->p.a2 = tau2 / (tau2 + Ts);
    state->p.b2 = (model->Rth2 * Ts) / (tau2 + Ts);

    state->p.a3 = tau3 / (tau3 + Ts);
    state->p.b3 = (model->Rth3 * Ts) / (tau3 + Ts);

    state->p.a4 = tau4 / (tau4 + Ts);
    state->p.b4 = (model->Rth4 * Ts) / (tau4 + Ts);

    state->p.Tambient = Tambient;
}


float Thermal_Step(ThermalState *state, float Power)
{
    state->y1 = state->p.a1 * state->y1 + state->p.b1 * Power;
    state->y2 = state->p.a2 * state->y2 + state->p.b2 * Power;
    state->y3 = state->p.a3 * state->y3 + state->p.b3 * Power;
    state->y4 = state->p.a4 * state->y4 + state->p.b4 * Power;

    return state->p.Tambient
         + state->y1
         + state->y2
         + state->y3
         + state->y4;
}

void ThermalModelInit(ThermalModel *thm)
{
    #ifdef GCMX020A
    thm->Rth1 = 0.51;
    thm->Cth1 = 0.01f;
    thm->Rth2 = 5.6f;
    thm->Cth2 = 1.9f;
    thm->Rth3 = 10.0f;
    thm->Cth3 = 5.6f;
    thm->Rth4 = 10.0f;
    thm->Cth4 = 11.317f;
    #endif

    //Thermal model holder - to be estimated from measurements
    #ifdef GCMX080A
    /*
    thm->Rth1 = 0.22f;
    thm->Cth1 = 0.0023f;
    thm->Rth2 = 0.41f;
    thm->Cth2 = 0.0123f;
    thm->Rth3 = 0.63f;
    thm->Cth3 = 0.0789f;
    thm->Rth4 = 0.2f;
    thm->Cth4 = 30.0f;
    */
    //Thermal model from AI regression analasis
    thm->Rth1 = 0.35f;
    thm->Cth1 = 0.0175f;
    thm->Rth2 = 0.59f;
    thm->Cth2 = 1.2f;
    thm->Rth3 = 0.56f;
    thm->Cth3 = 32.0f;
    thm->Rth4 = 0.45f;
    thm->Cth4 = 436.0f;
    #endif


    #ifdef FS01MR08
    thm->Rth1 = 0.0119f;
    thm->Cth1 = 0.458f;
    thm->Rth2 = 0.0422f;
    thm->Cth2 = 1.0f;
    thm->Rth3 = 0.0377f;
    thm->Cth3 = 8.17f;
    thm->Rth4 = 0.0149f;
    thm->Cth4 = 85.5f;
    #endif
}

void VirtualHeatsink_ThermalModelInit(ThermalModel *thm, float vhs_coeff)
{
    thm->Rth1 = thm->Rth1;
    thm->Cth1 = thm->Cth1*vhs_coeff;
    thm->Rth2 = thm->Rth2;
    thm->Cth2 = thm->Cth2*vhs_coeff;
    thm->Rth3 = thm->Rth3;
    thm->Cth3 = thm->Cth3;
    thm->Rth4 = thm->Rth4;
    thm->Cth4 = thm->Cth4;
}

void PI_Init(PI_Controller *pi,
             float kp,
             float ki,
             float ts,
             float u_min,
             float u_max,
             float initial_output)
{
    if (pi == 0) return;

    pi->kp = kp;
    pi->ki = ki;
    pi->ts = ts;
    pi->u_min = u_min;
    pi->u_max = u_max;

    pi->integrator = initial_output;
    pi->output = initial_output;
}

/* PI compute function */
float PI_Update(PI_Controller *pi, float error)
{
    if (pi == 0) return 0.0f;

    float p = pi->kp * error;

    /* Save previous integrator for anti-windup rollback */
    float integrator_prev = pi->integrator;

    /* Integrate */
    pi->integrator += pi->ki * pi->ts * error;

    /* Unsaturated output */
    float u = p + pi->integrator;

    /* Saturation + simple anti-windup */
    if (u > pi->u_max) {
        u = pi->u_max;

        if (error > 0.0f) {
            pi->integrator = integrator_prev;
        }
    }
    else if (u < pi->u_min) {
        u = pi->u_min;

        if (error < 0.0f) {
            pi->integrator = integrator_prev;
        }
    }

    pi->output = u;
    return u;
}

float current_coupling(float i, float inom)
{
float gain;
float gain_max = 5.0f, gain_min = 1.0;
gain = inom/i;
if (gain >= gain_max) gain = gain_max;
else if (gain <= gain_min) gain = gain_min;

return gain;
}

float ATC(PI_Controller *pid, float Tjref, float Tj, float I_pu, float I_nom, float ATC_activateRange)
{
float error = (Tjref - Tj)*current_coupling(I_pu, I_nom);
float u = PI_Update(pid, error);
if(Tj < ATC_activateRange) 
{error = 0.0f;
u = 1.0f;
}
else if(I_pu < (0.2f * I_nom))
{error = 0.0f;
u = 1.0f;
}
return  u;
}

float DeadTimeVoltageCompensation(unsigned int fsw_Hz, unsigned int deadtime, float Udc)
{

    float fsw_kHz = (float)fsw_Hz / 1000.0f;   // Hz → kHz
    float deadtime_ns = (float)deadtime;       // already in ns
    float C = 0.000001; // Ns and kHz scale
    float voltage_compensation = deadtime_ns * C * fsw_kHz * Udc * 2; //*2 for SVPWM, *1 for SPWM

    return voltage_compensation;
}