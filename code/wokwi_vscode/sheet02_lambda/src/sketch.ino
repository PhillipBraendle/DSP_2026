#include <Arduino.h>

/*
 * Sheet 2, Exercise 2.2 -- closed lambda control loop
 * (student template, Arduino Uno + lambda-probe chip)
 *
 *   D9  -> lam:INJ   fuel command as PWM (analogWrite, 490 Hz),
 *                    duty 50 % = stoichiometric quantity q = 1
 *   A0  <- lam:O2    switching lambda sensor, 0.1 V lean ... 0.9 V rich
 *   A1  <- lam:LAM   true lambda / 2 (ground truth, not used by the controller)
 *
 * Two-point controller with integrator (+ optional P jump), period 10 ms.
 * CSV output every 10 ms: t_ms,u_o2,lambda,q,period_ms
 */
const uint32_t TS_US = 1000; /* controller period 1 ms           */
const float U_THR = 0.45f;   /* rich/lean threshold in V          */
const float RATE = 0.2f;     /* integrator slope, q per second    */
const float PJUMP = 0.0f;    /* jump at each sensor switch        */
const int INJ_PIN = 9;
const uint32_t controll_loop_startup_delay_ms = 1000;
const uint32_t log_intervall_ms = 10;

uint32_t t_next_controll_step;
uint32_t t_last_period_start_ms = 0;
uint32_t period_ms = 0;
uint32_t last_log_time = 0;

bool was_rich_before = false;
float fuel_quantity_factor = 1.0f;

void do_controll_step(bool is_now_rich)
{
    // integration controll
    if (is_now_rich)
    {
        fuel_quantity_factor -= RATE * (TS_US / 1e6f);
    }
    else
    {
        fuel_quantity_factor += RATE * (TS_US / 1e6f);
    }

    // clamp fuel_quantity_factor
    if (fuel_quantity_factor < 0.5)
    {
        fuel_quantity_factor = 0.5;
    }
    if (fuel_quantity_factor > 1.5)
    {
        fuel_quantity_factor = 1.5;
    }
}

void log_data(float lambda_sensor_voltage, float lambda_ground_truth)
{
    if (!(millis() - last_log_time >= log_intervall_ms))
    {
        return;
    }
    last_log_time = millis();
    Serial.print(millis());
    Serial.print(",  ");
    Serial.print(lambda_sensor_voltage, 3);
    Serial.print(",  ");
    Serial.print(lambda_ground_truth, 3);
    Serial.print(",  ");
    Serial.print(fuel_quantity_factor, 4);
    Serial.print(",  ");
    Serial.println(period_ms);
}

void send_fuel_command()
{
    analogWrite(INJ_PIN, (int)(127.5f * fuel_quantity_factor + 0.5f));
}

void wait_for_next_controll_step()
{
    while ((long)(micros() - t_next_controll_step) <= 0)
    {
    }
}

void setup()
{
    Serial.begin(115200);
    pinMode(INJ_PIN, OUTPUT);
    analogWrite(INJ_PIN, 128);

    for (uint8_t i = 0; i < 10; i++)
    {
        Serial.println();
    }

    Serial.println("======= New run =======");
    Serial.println("t_ms,  u_o2,  lambda,  q,  period_ms");
    t_next_controll_step = micros();
}

void loop()
{
    wait_for_next_controll_step();
    t_next_controll_step += TS_US;

    float lambda_sensor_voltage = analogRead(A0) * (5.0f / 1023.0f);
    float lambda_ground_truth = 2.0f * analogRead(A1) * (5.0f / 1023.0f);

    bool is_now_rich = lambda_sensor_voltage > U_THR;

    static bool is_startup = true;
    if (is_startup && millis() >= controll_loop_startup_delay_ms)
    {
        is_startup = false;
    }

    if (!is_startup)
    {
        do_controll_step(is_now_rich);
        if (is_now_rich && !was_rich_before)
        {
            uint32_t now = millis();
            period_ms = now - t_last_period_start_ms;
            t_last_period_start_ms = now;
            fuel_quantity_factor = is_now_rich ? (fuel_quantity_factor - PJUMP) : (fuel_quantity_factor + PJUMP);
        }
    }
    was_rich_before = is_now_rich;

    log_data(lambda_sensor_voltage, lambda_ground_truth);
    send_fuel_command();
}
