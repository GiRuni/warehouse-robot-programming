#!/usr/bin/env bash
if ! ros2 service list 2>/dev/null | grep -q '^/submit_order$'; then
  echo "Il servizio /submit_order non c'e': e' avviato control.launch.py?"
  exit 1
fi

client() { ros2 run warehouse_control order_client "$@" 2>/dev/null; }

echo "Consumo in movimento portato da 2.0 a 3.0 %/m, per vedere la ricarica in pochi minuti"
ros2 param set /battery_simulator move_drain 3.0

echo
echo "Quattro ordini: dopo il terzo la batteria scende sotto il 35% e il robot deve andare a ricaricarsi"
client submit A C
client submit B A
client submit C B
client submit A B

echo
echo "Segui tutto con watch_status.py (circa 4-5 minuti reali)."
echo "Atteso: ordini 1, 2, 3 consegnati; poi TO_CHARGER, CHARGING fino a circa 95%; poi l'ordine 4."
echo "Per rimettere il consumo normale:  ros2 param set /battery_simulator move_drain 2.0"
