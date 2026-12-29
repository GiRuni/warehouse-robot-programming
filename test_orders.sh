#!/usr/bin/env bash
if ! ros2 service list 2>/dev/null | grep -q '^/submit_order$'; then
  echo "Il servizio /submit_order non c'e': e' avviato control.launch.py?"
  exit 1
fi

client() { ros2 run warehouse_control order_client "$@" 2>/dev/null; }

echo "=== 1. Tre ordini validi (atteso: id 1, 2, 3) ==="
client submit A C
client submit B A
client submit C B

echo
echo "=== 2. Ordini non validi (atteso: tutti refused) ==="
client submit A A
client submit X B
client submit charger A

echo
echo "=== 3. Annullo l'ordine 3, ancora in coda (atteso: OK) e uno inesistente (atteso: NOT canceled) ==="
client cancel 3
client cancel 99

echo
echo "=== 4. Dopo 4 s annullo l'ordine 1, in corso (atteso: OK, il robot si ferma e parte l'ordine 2) ==="
sleep 4
client cancel 1
sleep 1
echo "Riprovo ad annullare l'ordine 1 (atteso: NOT canceled, already finished)"
client cancel 1

echo
echo "Guarda watch_status.py: l'ordine 2 (B -> A) deve concludersi con DELIVERED."
