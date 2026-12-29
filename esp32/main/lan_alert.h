#pragma once
/* LAN-only alert endpoint (POST /alert) for the home Pi resident
 * notifier (earthquake early warning / rain). Started only when
 * CONFIG_MUSE_LAN_ALERT_TOKEN is non-empty. */
void lan_alert_start(void);
