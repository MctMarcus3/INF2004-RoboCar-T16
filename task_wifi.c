#include "pico/cyw43_arch.h"

/* In your Wi-Fi reconnect / initialization sequence: */
void wifi_connect_robust(const char *ssid, const char *password) {
  /* If already attempting or associated, force a clean disconnect first */
  cyw43_arch_wifi_connect_b_mode(false);
  cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);

  /* Allow CYW43 internal state machine to clear */
  tk_dly_tsk(100);

  /* Explicitly use WPA2_AES_PSK */
  int ret = cyw43_arch_wifi_connect_timeout_ms(
      ssid, password, CYW43_AUTH_WPA2_AES_PSK,
      15000 /* 15-second timeout instead of infinite wait */
  );

  if (ret == 0) {
    /* Successfully acquired IP */
    robot_state_lock();
    RobotState *st = robot_state_get();
    st->wifi_connected = TRUE;
    robot_state_unlock();
  } else {
    /* Connection failed or timed out; will retry next loop */
    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
  }
}
