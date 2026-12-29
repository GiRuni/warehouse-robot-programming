# Robot magazziniere con ricarica automatica (ROS 2 Lyrical + Gazebo)

Un robot a trazione differenziale gestisce ordini di consegna tra le stazioni di un magazzino simulato.
Gli ordini arrivano da un servizio, si accodano, vengono eseguiti uno alla volta, e quando la batteria
è bassa il robot va da solo alla stazione di ricarica. Progetto per il corso di Robot Programming
(Università di Salerno, A.A. 2026/2027).

## Cosa dimostra

| Componente ROS 2 | Dove |
|---|---|
| Nodi | `go_to_point_server`, `battery_simulator`, `order_manager`, `rviz_markers`, `order_client` |
| Topic | `/cmd_vel`, `/odom`, `/battery_level`, `/robot_status`, `/order_status`, `/warehouse_markers` |
| Messaggi custom | `RobotStatus`, `OrderStatus` |
| Servizi custom | `SubmitOrder`, `CancelOrder` (più `std_srvs/SetBool` per `/set_charging`) |
| Azione custom | `GoToPoint` |
| Parametri | file YAML caricato dal launch, modificabili a runtime con `ros2 param set` |
| Simulatore | Gazebo (fisica, DiffDrive) e RViz (modello, stazioni, stato) |

## Architettura

```
  order_client ──SubmitOrder / CancelOrder──▶ order_manager ──GoToPoint (action)──▶ go_to_point_server
                                                  │  ▲                                   │  ▲
                                  /set_charging   │  │ /battery_level            /cmd_vel│  │/odom
                                                  ▼  │                                   ▼  │
                                            battery_simulator ◀──────── /odom ──── ros_gz_bridge ◀──▶ Gazebo
                                                                                       │             (DiffDrive,
   /robot_status, /order_status ──▶ rviz_markers ──▶ /warehouse_markers ──▶ RViz   /tf, /clock,       mondo,
                                                                                  /joint_states      stazioni)
```

Il robot "vede" il mondo solo attraverso `/cmd_vel` e `/odom`: per questo la simulazione si potrebbe
sostituire con un nodo finto senza toccare la logica.

## Pacchetti

| Pacchetto | Tipo | Contenuto |
|---|---|---|
| `warehouse_interfaces` | ament_cmake | `msg/`, `srv/`, `action/` |
| `warehouse_control` | ament_python | i nodi, `config/params.yaml`, `launch/control.launch.py` |
| `warehouse_sim` | ament_cmake | mondo SDF, modello del robot, URDF, bridge, RViz, `launch/warehouse.launch.py` |

## Stazioni

| Stazione | x (m) | y (m) | Colore |
|---|---|---|---|
| `charger` | 0 | 0 | verde |
| `A` | 3 | 2 | blu |
| `B` | 3 | -2 | arancione |
| `C` | 6 | 0 | viola |

Il robot nasce sul `charger` rivolto verso +x, e le coordinate sono nel frame `odom`.

## Interfacce

- `RobotStatus`: `header`, `state` (`IDLE`, `TO_PICKUP`, `LOADING`, `TO_DROPOFF`, `UNLOADING`, `TO_CHARGER`, `CHARGING`), `battery_level`, `x`, `y`, `yaw`, `current_order_id`, `queue_length`
- `OrderStatus`: `order_id`, `pickup_station`, `dropoff_station`, `status` (`QUEUED`, `IN_PROGRESS`, `DELIVERED`, `CANCELLED`, `FAILED`), `info`
- `SubmitOrder`: `pickup_station`, `dropoff_station` → `accepted`, `order_id`, `message`
- `CancelOrder`: `order_id` → `success`, `message`
- `GoToPoint`: goal `x`, `y`; feedback `distance_remaining`, `heading_error`; result `success`, `elapsed_time`, `message`

## Comportamento dei nodi

- `go_to_point_server`: controllore proporzionale. Ruota sul posto se l'errore di direzione è grande, poi avanza correggendo la rotta. Accetta un solo goal alla volta, pubblica sempre uno stop quando termina e si ferma se `/odom` smette di arrivare.
- `battery_simulator`: la batteria scende con il tempo e con la distanza percorsa, non scende sul caricatore e sale solo su richiesta di `/set_charging` (che rifiuta se il robot non è fermo sul caricatore).
- `order_manager`: coda di ordini e macchina a stati. Tra un ordine e l'altro controlla la batteria: sotto `low_battery_threshold` va al caricatore, ricarica fino a `full_battery_threshold` e riprende.
- `rviz_markers`: disegna le stazioni e una scritta con lo stato sopra il robot.

Il tempo è sempre quello simulato (`use_sim_time`), perché Gazebo può girare più lento del tempo reale.

## Installazione

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-rviz2 ros-lyrical-robot-state-publisher python3-colcon-common-extensions
source /opt/ros/lyrical/setup.bash
cd ~/warehouse_ws
colcon build
source install/setup.bash
```

Il controllo dell'ambiente: `./check_env.sh`.

## Avvio

```bash
ros2 launch warehouse_sim warehouse.launch.py
```

Opzioni: `rviz:=false`, `control:=false` (solo simulazione), `headless:=true` (Gazebo senza finestra).

```bash
ros2 run warehouse_control order_client submit A C        # un ordine
ros2 run warehouse_control order_client cancel 1          # annulla l'ordine 1
ros2 run warehouse_control order_client random --count 5  # ordini casuali
python3 watch_status.py                                   # monitor testuale
```

## Parametri principali

| Nodo | Parametri |
|---|---|
| `go_to_point_server` | `max_linear`, `max_angular`, `min_linear`, `kp_linear`, `kp_angular`, `goal_tolerance`, `align_threshold`, `goal_timeout`, `odom_timeout` |
| `battery_simulator` | `initial_level`, `idle_drain`, `move_drain`, `charge_rate`, `charger_x`, `charger_y`, `charger_radius` |
| `order_manager` | `load_time`, `unload_time`, `max_queue`, `low_battery_threshold`, `full_battery_threshold`, `dock_settle_time`, `charge_timeout`, `charge_retry_delay`, `demo_order_*` |
| tutti | `station_names`, `station_x`, `station_y` (sezione `/**` del file YAML) |

I parametri decimali vanno scritti con il punto (`5.0`, non `5`).

## Prove

| Script | Cosa verifica |
|---|---|
| `drive_test.py [secondi] [lineare] [angolare]` | Guida a velocità fissa e confronta `/odom` con la posizione reale (`/ground_truth/odom`) |
| `test_go_to_point.sh` | Percorso `A → B → C → charger` con la action |
| `test_battery.sh` | Consumo, rifiuti e avvio della ricarica |
| `test_orders.sh` | Coda, ordini non validi, annullamenti |
| `test_charging.sh` | Quattro ordini con consumo alto: ricarica automatica a metà |
| `check_interfaces.sh` | Le cinque interfacce sono generate e importabili |
| `demo.sh` | Demo guidata di circa 5 minuti su tutti i componenti |

## Limiti noti

- Nessun evitamento di ostacoli: il robot va in linea retta tra le stazioni (il mondo non ha ostacoli sul percorso).
- La navigazione usa solo l'odometria, senza mappa né localizzazione; in simulazione l'errore misurato è di pochi millimetri.
- La batteria si controlla solo tra un ordine e l'altro, con una soglia fissa pensata per i consumi predefiniti. Una stima del costo dell'ordine prima di partire sarebbe il passo successivo.
- La coda degli ordini non sopravvive a un riavvio del nodo.
