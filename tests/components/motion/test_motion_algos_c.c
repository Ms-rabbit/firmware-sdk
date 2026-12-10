#include "sdk/motion/admittance_controller.h"
#include "sdk/motion/pid_controller.h"
#include "sdk/motion/quintic_scurve.h"

int main(void) {
    Sdk_PidController_t pid = {0};
    pid.kp = 1.0f;
    pid.lim_min = -10.0f;
    pid.lim_max = 10.0f;
    pid.sample_time_s = 0.001f;
    pid.wrap_period = 0.0f;
    float cmd = 0.0f;
    if (Sdk_Pid_Init(&pid) != STATUS_OK) {
        return 1;
    }
    if (Sdk_Pid_Update(&pid, 5.0f, 1.0f, &cmd) != STATUS_OK) {
        return 2;
    }

    Sdk_QuinticScurve_t sc = {0};
    if (Sdk_Scurve_Plan(&sc, 0.0f, 30.0f, 180.0f, 720.0f) != STATUS_OK) {
        return 3;
    }
    if (Sdk_Scurve_Step(&sc, 0.001f) != STATUS_OK) {
        return 4;
    }

    Sdk_AdmittanceState_t adm = {0};
    Sdk_AdmittanceParams_t params = {0.002f, 0.05f, 0.0f, 0.5f, 90.0f, -15.0f, 15.0f, 0.03f, false};
    float offset = 0.0f;
    if (Sdk_Admittance_Reset(&adm, 100U) != STATUS_OK) {
        return 5;
    }
    if (Sdk_Admittance_Step(&adm, &params, 5.0f, 1.0f, 110U, &offset) != STATUS_OK) {
        return 6;
    }
    if (Sdk_Admittance_DecayToZero(&adm, 20.0f, 0.03f, 120U, &offset) != STATUS_OK) {
        return 7;
    }
    return 0;
}
