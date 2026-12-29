#!/usr/bin/env bash
if ! ros2 service list 2>/dev/null | grep -q '^/set_charging$'; then
  echo "Il servizio /set_charging non c'e': e' avviato control.launch.py?"
  exit 1
fi

level() { ros2 topic echo /battery_level --once --field data 2>/dev/null | head -1; }
charging() { ros2 service call /set_charging std_srvs/srv/SetBool "{data: $1}" 2>/dev/null | tail -1; }
goto() {
  echo "--- vado a $1 ---"
  ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: $2, y: $3}" | grep -E "success|message"
}

echo "Livello iniziale: $(level) %  (atteso: 100 se il robot e' sul charger)"
echo
echo "Ricarica a batteria piena (atteso: success=False, battery already full):"
charging true
echo
goto "stazione A" 3.0 2.0
echo "Livello ad A: $(level) %"
echo "Ricarica lontano dal charger (atteso: success=False, not on the charger):"
charging true
echo
goto "charger" 0.0 0.0
echo "Livello al charger: $(level) %  (atteso: circa 83-86)"
echo
echo "Avvio ricarica (atteso: success=True):"
charging true
sleep 4
echo "Livello dopo 4 s reali di ricarica: $(level) %  (atteso: piu' alto di circa 10-15 punti)"
echo "Stop ricarica:"
charging false
