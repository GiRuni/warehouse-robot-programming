#!/usr/bin/env bash
# Demo guidata (circa 5-6 minuti). Prerequisiti: workspace "sourced" e
#   ros2 launch warehouse_sim warehouse.launch.py   gia' in esecuzione.
# Uso:  ./demo.sh          (passo per passo, premi Invio)
#       ./demo.sh --auto   (pause di 3 secondi, senza Invio)

AUTO=0
[ "$1" = "--auto" ] && AUTO=1

step()  { echo; echo "============================================================"; echo " $1"; echo "============================================================"; }
say()   { echo "  > $1"; }
run()   { echo; echo "\$ $*"; "$@"; }
pause() { if [ "$AUTO" = 1 ]; then sleep 3; else echo; read -r -p "  [Invio per continuare] " _; fi; }
field() { ros2 topic echo /robot_status --once --field "$1" 2>/dev/null | head -1; }

wait_state() {
  local t=0
  while [ "$t" -lt "$2" ]; do
    [ "$(field state)" = "$1" ] && return 0
    sleep 1; t=$((t + 2))
  done
  return 1
}

wait_idle() {
  local t=0
  while [ "$t" -lt "$1" ]; do
    if [ "$(field state)" = "0" ] && [ "$(field queue_length)" = "0" ]; then return 0; fi
    sleep 1; t=$((t + 2))
  done
  return 1
}

if ! ros2 node list 2>/dev/null | grep -q '/order_manager'; then
  echo "order_manager non trovato. Avvia prima: ros2 launch warehouse_sim warehouse.launch.py"
  exit 1
fi

step "0. Il sistema"
say "Gazebo simula il magazzino, i nodi ROS 2 gestiscono ordini, navigazione e batteria."
say "Consiglio: tieni aperti RViz e, in un altro terminale, python3 watch_status.py"
pause

step "1. SERVIZI: invio di tre ordini (richiesta e risposta)"
say "Un servizio e' una chiamata singola con risposta: adatto a operazioni rapide."
run ros2 interface show warehouse_interfaces/srv/SubmitOrder
run ros2 service call /submit_order warehouse_interfaces/srv/SubmitOrder "{pickup_station: 'A', dropoff_station: 'C'}"
run ros2 service call /submit_order warehouse_interfaces/srv/SubmitOrder "{pickup_station: 'B', dropoff_station: 'A'}"
run ros2 service call /submit_order warehouse_interfaces/srv/SubmitOrder "{pickup_station: 'C', dropoff_station: 'B'}"
say "Un ordine non valido viene rifiutato con il motivo:"
run ros2 service call /submit_order warehouse_interfaces/srv/SubmitOrder "{pickup_station: 'A', dropoff_station: 'A'}"
say "Annullo il terzo ordine, ancora in coda:"
run ros2 service call /cancel_order warehouse_interfaces/srv/CancelOrder "{order_id: 3}"
say "Il robot ha gia' iniziato a lavorare: guarda Gazebo e RViz."
pause

step "2. NODI: chi partecipa al sistema"
run ros2 node list
run ros2 node info /order_manager
say "Publishers, subscribers, service server e client, action client: tutto in un colpo d'occhio."
say "Per il grafo: rqt_graph (in un altro terminale)."
pause

step "3. TOPIC: flussi continui di dati"
run bash -c "ros2 topic list -t | grep -E 'cmd_vel|odom|battery|status|markers'"
run ros2 topic echo /robot_status --once
run timeout 20 ros2 topic echo /order_status --once
pause

step "4. MESSAGGI custom"
run ros2 interface show warehouse_interfaces/msg/RobotStatus
run ros2 interface show warehouse_interfaces/msg/OrderStatus
pause

step "5. Attendo che il robot finisca gli ordini (massimo 3 minuti)"
if wait_idle 180; then say "Ordini finiti: il robot e' IDLE con la coda vuota."; else say "Tempo scaduto: proseguo comunque."; fi

step "6. AZIONE: GoToPoint, un compito lungo con feedback e annullamento"
say "Il navigatore e' un action server: goal, feedback, risultato."
run ros2 action list -t
run ros2 action info /go_to_point
run ros2 interface show warehouse_interfaces/action/GoToPoint
say "Mando il robot al charger e guardo il feedback:"
run ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: 0.0, y: 0.0}" --feedback
say "Il server accetta un solo goal alla volta. Due goal insieme:"
ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: 6.0, y: 0.0}" > /dev/null 2>&1 &
sleep 3
run ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: 0.0, y: 3.0}"
say "Il secondo e' rifiutato; il primo prosegue fino alla stazione C."
wait
pause

step "7. PARAMETRI: impostazioni dei nodi, modificabili a runtime"
run ros2 param list /go_to_point_server
run ros2 param get /go_to_point_server max_linear
say "Dimezzo la velocita' massima mentre il sistema e' acceso:"
run ros2 param set /go_to_point_server max_linear 0.3
run ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: 3.0, y: 0.0}"
run ros2 param set /go_to_point_server max_linear 0.5
say "Le stazioni sono parametri condivisi da piu' nodi (sezione /** del file YAML):"
run ros2 param get /order_manager station_x
run ros2 param dump /battery_simulator
pause

step "8. BATTERIA E RICARICA: il robot decide da solo"
run ros2 topic echo /battery_level --once
say "Alzo la soglia di batteria bassa a 99%: il robot, a riposo, deve andare a ricaricarsi."
run ros2 param set /order_manager low_battery_threshold 99.0
if wait_state 6 120; then
  say "Il robot e' in ricarica (CHARGING). Rimetto la soglia a 35%."
else
  say "Non ho visto CHARGING entro il tempo: controlla watch_status.py."
fi
run ros2 param set /order_manager low_battery_threshold 35.0
wait_idle 90
run ros2 topic echo /battery_level --once

step "Fine"
say "Per approfondire: rqt_graph, ros2 run tf2_tools view_frames, python3 watch_status.py"
