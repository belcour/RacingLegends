#include "race/driveline.h"

#include <math.h>
#include <string.h>

double driveline_coulomb(double capacity, double required)
{
    if (required >= 0.0)
        return required < capacity ? -required : -capacity;
    return -required < capacity ? -required : capacity;
}

double driveline_clutch_torque(double engagement, double i_engine, double w_engine,
                               double tau_engine, double i_clutch, double w_clutch,
                               double tau_clutch, double dt)
{
    double w_common = (i_engine * w_engine + i_clutch * w_clutch + (tau_engine + tau_clutch) * dt) /
                      (i_engine + i_clutch);
    double required = i_clutch * (w_clutch - w_common) / dt + tau_clutch;
    return driveline_coulomb(DL_CLUTCH_CAPACITY * engagement, required);
}

double driveline_gearbox_drag(double w_clutch)
{
    return w_clutch * DL_GEARBOX_DRAG;
}

/* Solve A·x = b in place for a small dense system (partial pivoting); n <= 3. */
static void solve_small(int n, double a[3][3], double b[3])
{
    for (int c = 0; c < n; c++) {
        int piv = c;
        for (int r = c + 1; r < n; r++)
            if (fabs(a[r][c]) > fabs(a[piv][c]))
                piv = r;
        if (piv != c) {
            for (int k = 0; k < n; k++) {
                double t = a[c][k];
                a[c][k] = a[piv][k];
                a[piv][k] = t;
            }
            double t = b[c];
            b[c] = b[piv];
            b[piv] = t;
        }
        for (int r = c + 1; r < n; r++) {
            double f = a[r][c] / a[c][c];
            for (int k = c; k < n; k++)
                a[r][k] -= f * a[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = n - 1; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < n; k++)
            s -= a[r][k] * b[k];
        b[r] = s / a[r][r];
    }
}

/* The original writes out the closed form of each case (neutral / in gear × locked / open);
 * the general projection gives the same matrices. */
void driveline_projection(DrivelineProjection *out, const double inertia[DL_SHAFTS],
                          double ratio, double final_drive, bool clutch_locked)
{
    double j[3][DL_SHAFTS] = {{0}};
    int m = 0;
    j[m][DL_OUTSHAFT] = 1.0; /* ω_out − F(ω_LR + ω_RR)/2 = 0 */
    j[m][DL_LR] = -0.5 * final_drive;
    j[m][DL_RR] = -0.5 * final_drive;
    m++;
    if (ratio != 0.0) { /* ω_clutch − r·ω_out = 0 */
        j[m][DL_CLUTCH] = 1.0;
        j[m][DL_OUTSHAFT] = -ratio;
        m++;
    }
    if (clutch_locked) { /* ω_engine − ω_clutch = 0 */
        j[m][DL_ENGINE] = 1.0;
        j[m][DL_CLUTCH] = -1.0;
        m++;
    }
    double minv[DL_SHAFTS];
    for (int k = 0; k < DL_SHAFTS; k++)
        minv[k] = 1.0 / inertia[k];
    memset(out, 0, sizeof *out);
    /* Column c of P: Δω for ω = e_c, i.e. −M⁻¹Jᵀ·(JM⁻¹Jᵀ)⁻¹·J e_c. */
    for (int c = 0; c < DL_SHAFTS; c++) {
        double a[3][3], lam[3];
        for (int r = 0; r < m; r++) {
            for (int s = 0; s < m; s++) {
                double sum = 0.0;
                for (int k = 0; k < DL_SHAFTS; k++)
                    sum += j[r][k] * minv[k] * j[s][k];
                a[r][s] = sum;
            }
            lam[r] = j[r][c];
        }
        solve_small(m, a, lam);
        for (int k = 0; k < DL_SHAFTS; k++) {
            double sum = 0.0;
            for (int r = 0; r < m; r++)
                sum += j[r][k] * lam[r];
            out->p[k][c] = -minv[k] * sum;
        }
    }
}

void driveline_project(const DrivelineProjection *p, const double inertia[DL_SHAFTS],
                       double w[DL_SHAFTS], double dw[DL_SHAFTS], double dt,
                       double *reaction_x, double *reaction_y)
{
    double d[DL_SHAFTS];
    for (int r = 0; r < DL_SHAFTS; r++) {
        double s = 0.0;
        for (int c = 0; c < DL_SHAFTS; c++)
            s += p->p[r][c] * w[c];
        d[r] = s;
    }
    double rx = 0.0, ry = 0.0;
    for (int k = 0; k < DL_SHAFTS; k++) {
        w[k] += d[k];
        if (dw)
            dw[k] = d[k];
        double t = inertia[k] * (d[k] / dt);
        if (k <= DL_OUTSHAFT)
            rx -= t;
        else
            ry -= t;
    }
    if (reaction_x)
        *reaction_x = rx;
    if (reaction_y)
        *reaction_y = ry;
}

double driveline_lsd_capacity(double tau_clutch, double tau_engine, double engagement,
                              double ratio, double final_drive, double k_coast, double k_power)
{
    double t = engagement < DL_CLUTCH_LOCK ? tau_clutch : tau_engine + tau_clutch;
    double x = ratio * final_drive * t;
    return x < 0.0 ? -(x * k_coast) : x * k_power;
}

double driveline_lsd_torque(double capacity, double i_lr, double w_lr, double tau_lr,
                            double i_rr, double w_rr, double tau_rr, double dt)
{
    double w_common = (i_lr * w_lr + i_rr * w_rr + (tau_lr + tau_rr) * dt) / (i_lr + i_rr);
    double required = i_lr * (w_lr - w_common) / dt + tau_lr;
    return driveline_coulomb(capacity, required);
}

double driveline_brake_capacity(double brake, double gain, double w, double rolling_torque)
{
    return brake * gain + DL_BRAKE_DRAG + w * w * DL_BRAKE_DRAG_W2 + rolling_torque;
}

double driveline_brake_torque(double capacity, double inertia, double w, double tau, double dt)
{
    return driveline_coulomb(capacity, inertia * w / dt + tau);
}
