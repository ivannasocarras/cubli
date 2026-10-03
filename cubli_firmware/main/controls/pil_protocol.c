/*
PIL wire protocol. See pil_protocol.h for the line formats.

Both control laws are called through their real entry points -
balance_control_step() and corner_control_step() - not copies, so a passing PIL
run is evidence about the shipped code.
*/

#include "pil_protocol.h"

#include <stdio.h>
#include <string.h>

#include "balance_control.h"
#include "corner_balance_control.h"

void pil_state_init(pil_state_t *st)
{
    st->edge_dir_cw = true;
    for (int w = 0; w < 3; w++) st->corner_dir_cw[w] = true;
}

bool pil_handle_line(const char *line, pil_state_t *st, char *out, size_t out_len)
{
    if (line == NULL || out == NULL || out_len == 0)
    {
        return false;
    }

    if (strncmp(line, "PILPING", 7) == 0)
    {
        snprintf(out, out_len, "PILREADY");
        return true;
    }

    // Gain echo. Checked before PILQ* so the shorter tag cannot shadow it.
    if (strncmp(line, "PILGC", 5) == 0)
    {
        int n = snprintf(out, out_len, "PILKC");
        for (int w = 0; w < 3 && n > 0 && (size_t)n < out_len; w++)
        {
            for (int i = 0; i < 7 && (size_t)n < out_len; i++)
            {
                n += snprintf(out + n, out_len - (size_t)n, ",%.6f",
                              (double)CORNER_LQR_K[w][i]);
            }
        }
        return true;
    }

    // CORNER before EDGE: "PILQC," starts with "PILQ".
    if (strncmp(line, "PILQC,", 6) == 0)
    {
        float th[2], rate[2], w[3];
        if (sscanf(line + 6, "%f,%f,%f,%f,%f,%f,%f",
                   &th[0], &th[1], &rate[0], &rate[1], &w[0], &w[1], &w[2]) != 7)
        {
            snprintf(out, out_len, "PILERR,parse");
            return true;
        }

        const corner_command_t c =
            corner_control_step(th, rate, w, st->corner_dir_cw);
        for (int i = 0; i < 3; i++) st->corner_dir_cw[i] = c.dir_cw[i];

        snprintf(out, out_len,
                 "PILRC,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d",
                 (double)c.omega_cmd[0], (double)c.omega_cmd[1], (double)c.omega_cmd[2],
                 (double)c.effort_pct[0], (double)c.effort_pct[1], (double)c.effort_pct[2],
                 c.dir_cw[0] ? 1 : 0, c.dir_cw[1] ? 1 : 0, c.dir_cw[2] ? 1 : 0,
                 c.stopped[0] ? 1 : 0, c.stopped[1] ? 1 : 0, c.stopped[2] ? 1 : 0);
        return true;
    }

    if (strncmp(line, "PILQ,", 5) == 0)
    {
        float theta = 0.0f, theta_dot = 0.0f, omega = 0.0f;
        if (sscanf(line + 5, "%f,%f,%f", &theta, &theta_dot, &omega) != 3)
        {
            snprintf(out, out_len, "PILERR,parse");
            return true;
        }

        const balance_command_t cmd =
            balance_control_step(theta, theta_dot, omega, st->edge_dir_cw);
        st->edge_dir_cw = cmd.dir_cw;

        snprintf(out, out_len, "PILR,%.4f,%.3f,%d,%d",
                 (double)cmd.omega_cmd, (double)cmd.effort_pct,
                 cmd.dir_cw ? 1 : 0, cmd.stopped ? 1 : 0);
        return true;
    }

    // Anything else is console noise or a half-line from a host reset: no
    // reply, so it can never be mistaken for state.
    return false;
}
