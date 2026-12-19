#!/usr/bin/env python3
"""
ag_motion_tests.py
==================
Algoritmo Genético (DEAP) para sintonizar las ganancias PID (Kp, Ki, Kd)
del nodo mecanum_kinematic_node.py mediante pruebas de movimiento puro.

Sin Nav2. Sin AMCL. Sin mapa.
El robot recibe /cmd_vel directo y el fitness se mide con /odom publicado
por mecanum_odometry_node.py (cinemática directa desde /joint_states).

Pruebas vigentes (fitness = W1·P1 + W2·P2 + W3·P3 + W4·P4):
  P1 — Línea recta: avanza y retrocede en X.
  P2 — Rotación pura: gira +90° y -90° sobre el mismo punto (ida y vuelta).
  P3 — Combinada: avanza en X, gira -90°, avanza en X (nueva orientación).
  P4 — Lateral: se desplaza a la izquierda y regresa a la derecha en Y.

Tras cada teleport, se llama al servicio ~/reset_pose de mecanum_odometry_node
para que la odometría acumulada vuelva a (0, 0, π/2), coherente con Gazebo.

EJECUCIÓN
  # T1 — simulación
  ros2 launch omni_dofbot_bringup omni_dofbot_controller.launch.py world:=arena_pid_tuning.world
  # T2 — cinemática PID
  ros2 run omni_dofbot_bringup mecanum_kinematic_node.py
  # T3 — odometría (lanzar antes del AG)
  ros2 run omni_dofbot_bringup Mecanum_odometry_node.py
  # T4 — este nodo
  ros2 run omni_dofbot_bringup ag_motion_tests.py

DEPENDENCIAS:
  pip install deap --break-system-packages

══════════════════════════════════════════════════════════════════════════════
CHANGELOG respecto a la versión anterior (documentado para la tesis)
══════════════════════════════════════════════════════════════════════════════
1. SINCRONIZACIÓN DE SegmentLog (bug de graficado):
   Antes, las listas de cada segmento (t, vx_ref/real, vy_ref/real,
   wz_ref/real, pos_err, x/y/yaw ref/real) se llenaban desde DOS lugares
   distintos y con distinta frecuencia: el bucle de control de _drive()/
   _rotate() (a CTRL_DT=20Hz) Y el callback _odom_cb() (a la tasa real de
   /odom). Esto producía listas de longitudes distintas y descoordinadas,
   por lo que los guards `len(seg.t) == len(seg.X)` en _build_plots()
   fallaban silenciosamente, dejando las gráficas de P1/P2/P3 y pose
   X/Y/Yaw completamente vacías. Ahora _odom_cb() es la ÚNICA fuente de
   verdad: todas las listas de un segmento se llenan juntas, una vez por
   mensaje de /odom recibido, garantizando longitudes siempre iguales.

2. ROBUSTEZ DEL HILO DEL BRAZO:
   _run_test1/2/3 ahora envuelven las primitivas de movimiento en
   try/finally, garantizando que _stop_arm() se ejecute incluso si
   _drive()/_rotate() lanzan una excepción a mitad de una prueba. Esto
   evita que el hilo daemon del brazo siga publicando después de que
   rclpy empiece a destruir el nodo (causa de un InvalidHandle observado
   en una corrida previa).

3. ELITISMO EN EL BUCLE PRINCIPAL DEL AG:
   La versión anterior seleccionaba con selTournament únicamente sobre
   `offspring`, sin reinyectar el HallOfFame a la población de trabajo.
   Análisis del log de una corrida de 50 generaciones x 100 individuos
   mostró DOS regresiones documentadas del mínimo histórico (gen 12→13 y
   gen 33→34, donde el mejor individuo encontrado se perdía de la
   población) y dos mesetas largas sin ninguna mejora (gen 18-33 y
   34-45, 28 de 50 generaciones sin cambio). Ahora los mejores `len(hof)`
   individuos se reinyectan a la población tras cada selección.

4. KD_RANGE AMPLIADO (0.0, 0.5) -> (0.0, 1.0):
   En casi todas las generaciones de la corrida analizada, el mejor
   individuo reportaba Kd exactamente en el límite superior del rango
   anterior (0.5), señal clásica de que el óptimo real podría estar más
   allá del límite explorable. Se amplía para verificar.

5. SIGMA DE MUTACIÓN POR PARÁMETRO:
   mutGaussian usaba sigma=0.5 fijo para los tres genes, pese a que sus
   rangos son muy distintos (Kp: 0-20, Ki: 0-50, Kd: 0-1). Esto hacía la
   exploración de Kp/Ki extremadamente lenta (~1-2% del rango) y la de Kd
   excesivamente brusca (~50-100% del rango). Ahora sigma se escala
   aproximadamente al 7-8% del rango de cada parámetro.

6. DETECCIÓN DE VOLCADURA (roll/pitch):
   Se añadió extracción de roll/pitch del cuaternión de /odom en
   _odom_cb() y una bandera _tipped verificada en _drive()/_rotate() y al
   inicio de cada _run_testN(). Antes solo se detectaban fallos por
   timeout u overshoot de posición; un individuo cuyo robot volcara
   podía recibir error de posición pequeño (al no moverse) y ser
   calificado como buen desempeño por error. Se aplica el mismo
   PENALTY_TO ya usado para timeouts.

7. DESCARTE POR RTF CON LÍMITE DE INTENTOS:
   _gated() Durante la evolución, tras RTF_MAX_RETRIES (=3)
   intentos fallidos con las mismas ganancias se lanza RTFExhausted: el
   individuo se DESCARTA y su lugar lo ocupa un nuevo controlador aleatorio.
   El contador de individuo (_current_idx) NO avanza con un descarte, solo
   con evaluaciones válidas. record_best() y los sintonizadores ZN siguen
   reintentando sin límite (max_attempts=None), porque ahí no se puede
   sustituir el controlador.

8. REINICIO ITERATIVO CON SEMILLA:
   Ronda 1: la población inicial incluye la semilla [Kp=1, Ki=0, Kd=0]
   (valores por defecto del nodo) y se corren las N_GEN generaciones
   completas. Al terminar, la mejor solución global pasa a ser la semilla
   de la ronda siguiente. En las rondas >= 2, tras la primera generación se
   compara el mejor fitness contra el de la semilla: si no mejoró al menos
   MIN_IMPROVEMENT_GEN1 (10 %), la prueba termina y se conserva el mejor
   controlador global; si mejoró, la ronda se completa y se repite el ciclo.
   MAX_ROUNDS es solo un tope de seguridad.

10. REVISIÓN DE RESULTADOS (Kp ≈ 0 y salto del fitness al final):
   a) La "última generación" con fitness más alto es la 1a generación de la
      ronda siguiente (población nueva, HallOfFame nuevo, semilla reevaluada
      con ruido). Ahora la gráfica marca el inicio de cada ronda.
   b) _teleport() reinicia el PID y el filtro del motor ANTES de teletransportar
      (antes el robot seguía rodando 4-6 cm tras el teleport).
   c) Término opcional W_VEL de seguimiento de velocidad (0.0 = costo original).
      El costo original no castiga la oscilación de velocidad, por eso Kp
      apenas influye en el fitness.

11. REPETIBILIDAD, GROUND TRUTH Y RECURSOS:
   a) SEED / AG_SEED fija la semilla de random (protocolo: >= 5 por simulador).
   b) Se suscribe a GT_TOPIC (/ground_truth/odom). /odom sale de los encoders
      y no ve el deslizamiento: por eso vx de P1 y vy de P4 salían idénticas.
      SegmentLog guarda también la velocidad y pose reales, y cada evaluación
      guarda v_real/v_cmd en régimen con /odom y con ground truth ("slip").
      La volcadura se detecta también con el roll/pitch del ground truth.
   c) El JSON incluye "entorno" (simulador, modo ros2/lockstep, semilla,
      versiones), "recursos" (tiempo total de simulación y de pared, RTF, CPU,
      RAM, evaluaciones válidas/repetidas/descartadas por RTF) e
      "individuals" (todas las evaluaciones).
   d) CONFIGS_CSV / AG_CONFIGS: evalúa una lista fija de configuraciones
      CONFIG_REPS veces (ag_configs.json), para comparar rankings entre
      simuladores con más configuraciones.
"""

import math, time, threading, subprocess, random, json, os, webbrowser
import sys, platform, resource
# Reloj y hilos de PARED (CHANGELOG #11): los usa solo la medición de recursos.
# El modo en paso fijo reemplaza `time`/`threading` de este módulo, no estos.
import time as _wall_time, threading as _wall_threading
from dataclasses import dataclass, field
from typing import List

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter as RclpyParameter
from rclpy.time import Time

from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Twist, Pose, Point, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from std_srvs.srv import Empty
from ros_gz_interfaces.srv import SetEntityPose
from ros_gz_interfaces.msg import Entity

from deap import base, creator, tools, algorithms

# ══════════════════════════════════════════════════════════════════════════════
# CONFIGURACIÓN
# ══════════════════════════════════════════════════════════════════════════════

WORLD_NAME   = "arena_pid_tuning"
ROBOT_NAME   = "omni_dofbot"

# ── Distancias / ángulos de prueba ────────────────────────────────────────────
# El robot se teleporta con yaw=π/2 (frente apuntando al eje +Y largo de la
# arena). DIST_X en las primitivas corresponde al avance frontal del robot,
# que en el marco del mundo se mueve en la dirección Y.
DIST_X      = 0.80   # m — recta P1 / P3  (aprovecha el largo de 1.10 m)
DIST_Y      = 0.80   # m — recta P4
DIST_RETURN = 0.30   # m — avance corto de regreso en P3 tras el giro
ROT_ANGLE   = math.pi / 2   # rad — ángulo de giro usado en P2 y P3 (90°)

# ── Velocidades de referencia cmd_vel ─────────────────────────────────────────
VX_REF = 0.40   # m/s
VY_REF = 0.40   # m/s  (no usado por las pruebas vigentes, se conserva por compatibilidad)
WZ_REF = 1.00   # rad/s

# ── Lazo de control ───────────────────────────────────────────────────────────
RTF_MIN = 0.90
RTF_MAX_RETRIES = 3   # Intentos por controlador antes de descartarlo
CTRL_DT      = 0.05   # s  (20 Hz)
SETTLE_TIME  = 0.30   # s  pausa entre segmentos
TIMEOUT_MOVE = 8     # s  timeout traslación
TIMEOUT_ROT  = 8    # s  timeout rotación
POS_TOL      = 0.04   # m  umbral "llegó"
YAW_TOL      = 0.05   # rad umbral "rotó"
MAX_POS_ERROR_ABORT = 1.0   # m — si se dispara esto, el PID es catastrófico
MAX_YAW_ERROR_ABORT = math.pi * 0.75  # rad
# ── Detección de volcadura ────────────────────────────────────────────────
ROLL_PITCH_TOL  = math.radians(15)   # rad — inclinación máxima aceptable
TIP_SETTLE_WAIT = 0.30                # s — margen tras teleport antes de verificar


# ── AG ──────────────────────────────────────────────────────────────────────
POP_SIZE    = 35
N_GEN       = 30
CX_PROB     = 0.55
MUT_PROB    = 0.25
# Kp del fabricante=0.8, Ki=0.06, Kd=0.5 — mismo dominio que este PID
# (error en mm/s, salida en PWM crudo), por lo que sirven como ancla
# directa de referencia, no como una conversión aproximada.
KP_RANGE    = (0.0, 5.0)    # ~6× el valor del fabricante, margen para ser más agresivo
KI_RANGE    = (0.0, 1.0)    # ~16× el valor del fabricante (0.06 es pequeño;
                             # rango angosto para que el AG tenga resolución
                             # cerca del óptimo esperado, no solo cerca de 1.0)
KD_RANGE    = (0.0, 2.0)    # ~4× el valor del fabricante

# CHANGELOG #5 — sigma por parámetro, ~7-8% del rango de cada gen, en vez de
# un sigma=0.5 fijo que hacía la exploración de Kp/Ki muy lenta y la de Kd
# demasiado brusca.

MUT_SIGMA   = [0.40, 0.08, 0.16]   # [Kp, Ki, Kd]
GAIN_DECIMALS = 3   # resolución máxima "perceptible" de Kp/Ki/Kd

# ── Reinicio iterativo con semilla ─────────────────────────────
SEED_INICIAL             = [1.0, 0.0, 0.0]   # [Kp, Ki, Kd] semilla de la ronda 1
MIN_IMPROVEMENT_GEN1     = 0.10              # mejora mínima (10 %) tras la 1a generación
                                             # de las rondas >= 2 para continuar
MAX_ROUNDS               = 10                # tope de seguridad de rondas
MAX_CONSECUTIVE_DISCARDS = 10                # descartes seguidos en un mismo hueco antes
                                             # de abortar (Gazebo claramente sobrecargado)

W1, W2, W3, W4  = 0.25, 0.20, 0.30, 0.25     # pesos P1 (recta), P2 (giro), P3 (combinada), P4 (lateral)
PENALTY_TO  = 50.0

# CHANGELOG #10 — término opcional de seguimiento de velocidad. El costo original
# mide posición contra la meta y tiempo, pero no la forma de la velocidad: una
# velocidad oscilante casi no cuesta (o incluso baja el ITAE porque llega antes),
# así que el AG no distingue Kp, que es la ganancia que amortigua.
# Con W_VEL > 0 cada prueba suma W_VEL·RMS(v_real − v_ref)/REF, con el RMS
# calculado sobre todos los segmentos medidos de la prueba.
# W_VEL = 0.0 deja el costo IDÉNTICO al original.
W_VEL        = 0.0
VEL_RMS_REF  = 0.04   # m/s   (10 % de VX_REF) — P1, P3, P4
WZ_RMS_REF   = 0.10   # rad/s (10 % de WZ_REF) — P2

# CHANGELOG #11 — repetibilidad, ground truth y recursos.
# SEED: semilla de `random` (población, cruza y mutación de DEAP). None = sin
#   fijar. También con la variable de entorno AG_SEED. El protocolo pide al
#   menos 5 semillas por simulador.
SEED = None
# GT_TOPIC: pose y velocidad REALES del chasis (velocidades en el marco del
#   robot). MuJoCo: lo publica mujoco_bridge_node. Gazebo: OdometryPublisher
#   (omni_dofbot_controllers.xacro) + puente en omni_dofbot_controller.launch.py.
#   /odom viene de los encoders y NO ve el deslizamiento de los rodillos; las
#   razones v_real/v_cmd del JSON salen de aquí ("gt") y, para comparar, de
#   /odom ("odom"). Si no llega, quedan en null.
GT_TOPIC = "/ground_truth/odom"
# MODO: cómo corre el AG; se guarda en el JSON. "ros2" = ROS 2 real (Gazebo o
#   mujoco_bridge_node). run_ag_mujoco.py lo cambia a "lockstep".
MODO = "ros2"
# CONFIGS_CSV: CSV con kp,ki,kd[,nombre] -> en vez del AG, evalúa esas
#   configuraciones CONFIG_REPS veces cada una (para comparar rankings entre
#   simuladores con más de 3 configuraciones). Variables AG_CONFIGS y AG_REPS.
CONFIGS_CSV = None
CONFIG_REPS = 1
OUT_CONFIGS = "ag_configs.json"

# ── Brazo Dofbot — coreografía determinista ───────────────────────────────────
ARM_JOINTS = ["arm_joint_01","arm_joint_02","arm_joint_03",
              "arm_joint_04","arm_joint_05"]
GRIP_JOINTS = ["grip_joint"]
ARM_TOPIC   = "/dofbot_trajectory_controller/joint_trajectory"
GRIP_TOPIC  = "/dofbot_gripper_controller/joint_trajectory"
ARM_MOVE_DUR = 1     # s
ARM_HOLD_DUR = 1.0   # s

# ── Brazo Dofbot — pick & place lado a lado ───────────────────────────────────
ARM_HOME       = [ 0.00,  0.00,  0.00,  0.00, 1.57]
ARM_PICK_LEFT  = [-1.20, -1.25, -0.7, -0.3, 1.57]
ARM_PICK_RIGHT = [ 1.20, -1.25, -0.7, -0.3, 1.57]

ARM_CHOREOGRAPHY = [(1,4), (3,2), (5,1)]
GRIP_OPEN   = 0.0  #Cambio para fijar al diametro de la carga
GRIP_CLOSED = -0.75

# ── Salidas ───────────────────────────────────────────────────────────────────
OUT_PNG  = "ag_results.png"
OUT_HTML = "ag_results.html"
OUT_JSON = "ag_results.json"

class RTFExhausted(Exception):
    """Se agotaron los intentos con RTF >= RTF_MIN para un mismo controlador."""
    pass

# ══════════════════════════════════════════════════════════════════════════════
# Estructuras de datos para logging
# ══════════════════════════════════════════════════════════════════════════════
@dataclass
class SegmentLog:
    name:    str
    t:       List[float] = field(default_factory=list)
    vx_ref:  List[float] = field(default_factory=list)
    vy_ref:  List[float] = field(default_factory=list)
    wz_ref:  List[float] = field(default_factory=list)
    vx_real: List[float] = field(default_factory=list)
    vy_real: List[float] = field(default_factory=list)
    wz_real: List[float] = field(default_factory=list)
    pos_err: List[float] = field(default_factory=list)
    # ── Pose deseada vs obtenida (series de tiempo) ─────────────────────────
    x_ref:    List[float] = field(default_factory=list)
    y_ref:    List[float] = field(default_factory=list)
    yaw_ref:  List[float] = field(default_factory=list)
    x_real:   List[float] = field(default_factory=list)
    y_real:   List[float] = field(default_factory=list)
    yaw_real: List[float] = field(default_factory=list)
    # CHANGELOG #11 — ground truth (NaN si no llega GT_TOPIC)
    vx_gt:    List[float] = field(default_factory=list)
    vy_gt:    List[float] = field(default_factory=list)
    wz_gt:    List[float] = field(default_factory=list)
    x_gt:     List[float] = field(default_factory=list)
    y_gt:     List[float] = field(default_factory=list)
    yaw_gt:   List[float] = field(default_factory=list)

@dataclass
class IndividualLog:
    gen: int; idx: int
    kp: float; ki: float; kd: float
    cost_p1: float = 0.0; cost_p2: float = 0.0; cost_p3: float = 0.0; cost_p4: float = 0.0
    fitness: float = 0.0
    segments_p1: List[SegmentLog] = field(default_factory=list)
    segments_p2: List[SegmentLog] = field(default_factory=list)
    segments_p3: List[SegmentLog] = field(default_factory=list)
    segments_p4: List[SegmentLog] = field(default_factory=list)
    rtf_mean: float = float('nan')
    rtf_min: float = float('nan')
    retries: int = 0
    round: int = 1
    slip: dict = field(default_factory=dict)   # CHANGELOG #11 — v_real/v_cmd por prueba

@dataclass
class GenLog:
    gen: int
    min_fit: float; mean_fit: float; max_fit: float
    best_kp: float; best_ki: float; best_kd: float
    round: int = 1

# ══════════════════════════════════════════════════════════════════════════════
# DEAP
# ══════════════════════════════════════════════════════════════════════════════
creator.create("FitnessMin", base.Fitness, weights=(-1.0,))
creator.create("Individual", list, fitness=creator.FitnessMin)

# ══════════════════════════════════════════════════════════════════════════════
# Pose 2D
# ══════════════════════════════════════════════════════════════════════════════
class Pose2D:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
    def copy(self): return Pose2D(self.x, self.y, self.yaw)
    def dist(self, o): return math.hypot(self.x-o.x, self.y-o.y)

# ══════════════════════════════════════════════════════════════════════════════
# Muestreo de reloj de simulacion, sin suscripcion extra a /clock
# ══════════════════════════════════════════════════════════════════════════════
class RtfMonitor:
    """RTF = Δt_sim / Δt_pared.
    mean: sobre TODA la evaluación (robusto al retraso del executor).
    min : mínimo en ventanas largas de pared (no mide jitter puntual)."""
    def __init__(self, node, window=3.0):
        self._node, self._window = node, window
        self._lock = threading.Lock()
        self._active = False
        self._s_begin = self._w_begin = 0.0
        self._wins = []
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        s0, w0 = self._node._now(), time.monotonic()
        while True:
            time.sleep(self._window)
            s1, w1 = self._node._now(), time.monotonic()
            with self._lock:
                if self._active:
                    self._wins.append((s1 - s0) / (w1 - w0))
            s0, w0 = s1, w1

    def begin(self):
        with self._lock:
            self._s_begin, self._w_begin = self._node._now(), time.monotonic()
            self._wins, self._active = [], True

    def end(self):
        s_end, w_end = self._node._now(), time.monotonic()
        with self._lock:
            self._active = False
            wins = list(self._wins)
            dw = w_end - self._w_begin
            mean = (s_end - self._s_begin) / dw if dw > 0 else 0.0
        return mean, (min(wins) if wins else mean)

# ══════════════════════════════════════════════════════════════════════════════
# Nodo principal
# ══════════════════════════════════════════════════════════════════════════════
class AGMotionEvaluator(Node):

    def __init__(self):
        super().__init__("ag_motion_evaluator",
        parameter_overrides=[RclpyParameter('use_sim_time', RclpyParameter.Type.BOOL, True)])
        cbg = ReentrantCallbackGroup()

        # ── Publishers ────────────────────────────────────────────────────────
        self._cmd_pub  = self.create_publisher(Twist, "/cmd_vel", 10)
        self._arm_pub  = self.create_publisher(JointTrajectory, ARM_TOPIC,  10)
        self._grip_pub = self.create_publisher(JointTrajectory, GRIP_TOPIC, 10)

        self._pub_err   = self.create_publisher(Float64, "ag_live_error",    qos_profile_sensor_data)
        self._pub_vref  = self.create_publisher(Float64, "ag_live_vel_ref",  qos_profile_sensor_data)
        self._pub_vreal = self.create_publisher(Float64, "ag_live_vel_real", qos_profile_sensor_data)

        # ── Pose deseada vs obtenida — tópicos en vivo ──────────────────────────
        self._pub_x_ref   = self.create_publisher(Float64, "ag_live_x_ref",   qos_profile_sensor_data)
        self._pub_y_ref   = self.create_publisher(Float64, "ag_live_y_ref",   qos_profile_sensor_data)
        self._pub_yaw_ref = self.create_publisher(Float64, "ag_live_yaw_ref", qos_profile_sensor_data)
        self._pub_x_real   = self.create_publisher(Float64, "ag_live_x_real",   qos_profile_sensor_data)
        self._pub_y_real   = self.create_publisher(Float64, "ag_live_y_real",   qos_profile_sensor_data)
        self._pub_yaw_real = self.create_publisher(Float64, "ag_live_yaw_real", qos_profile_sensor_data)

        # ── Clientes de servicio ──────────────────────────────────────────────
        self._pid_cli = self.create_client(
            SetParameters, "/mecanum_kinematic_node/set_parameters",
            callback_group=cbg)

        self._tp_cli = self.create_client(
            SetEntityPose, f"/world/{WORLD_NAME}/set_entity_pose",
            callback_group=cbg)

        # Cliente para resetear la odometría de mecanum_odometry_node
        self._reset_odom_cli = self.create_client(
            Empty, '/mecanum_odometry_node/reset_pose',
            callback_group=cbg)

        # Cliente para resetear PID + filtro de motor de mecanum_kinematic_node
        self._reset_ctrl_cli = self.create_client(
            Empty, '/mecanum_kinematic_node/reset_controller_state',
            callback_group=cbg)

        # ── Estado de odometría ───────────────────────────────────────────────
        self._lock         = threading.Lock()
        self._pose         = Pose2D()
        self._origin       = Pose2D()
        self._vel_real     = (0.0, 0.0, 0.0)
        self._current_vref = (0.0, 0.0, 0.0)
        self._itae_accum   = 0.0
        self._tipped = False   # bandera de volcadura, actualizada en _odom_cb

        # Tiempos reales para cálculo matemático riguroso de ITAE
        self._start_eval_t = 0.0
        self._last_odom_t  = 0.0

        self._itae_target  = Pose2D()
        self._verr = [0.0, 0.0, 0.0]   # ∫|Δv|²dt, ∫Δwz²dt, ∫dt del segmento (CHANGELOG #10)
        self._seg_vrms = []            # (rms_lin, rms_ang) por segmento de la prueba
        self._gt = None                # (x, y, yaw, vx, vy, wz) del ground truth (CHANGELOG #11)
        self._gt_msgs = 0
        self._tipped_gt = False
        self._seg_slip = []            # (componente, razón odom, razón gt) por segmento
        self._slip_current = {}
        self._yaw_ref_live = 0.0
        self._measuring    = False
        self._seg_log: SegmentLog = None

        self.create_subscription(
            Odometry, "/odom", self._odom_cb, qos_profile_sensor_data, callback_group=cbg)
        self.create_subscription(
            Odometry, GT_TOPIC, self._gt_cb, qos_profile_sensor_data, callback_group=cbg)

        # ── Logging AG ────────────────────────────────────────────────────────
        self._all_individuals: List[IndividualLog] = []
        self._gen_logs:        List[GenLog]        = []
        self._current_gen = 0
        self._current_idx = 0
        self._arm_active  = False

        # CHANGELOG #7/#8 — estado de rondas y descartes por RTF
        self._current_round = 1
        self._gen_offset    = 0      # generaciones acumuladas de rondas previas
        self._discarded     = []     # controladores descartados por RTF
        self._round_logs    = []     # resumen de cada ronda

        # CHANGELOG #6 — timestamp de arranque, usado para reportar tiempo
        # transcurrido junto con el progreso de generación/individuo en cada
        # evaluación (ver evaluate()), así se puede seguir el avance real de
        # una corrida larga sin adivinar en qué punto va.
        self._eval_start_time = time.time()

        self._rtf = RtfMonitor(self)

        self.get_logger().info("AGMotionEvaluator listo.")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _sleep(self, sec: float):
        """Espera `sec` s de SIMULACIÓN, con watchdog de pared por si Gazebo se pausa."""
        t_end, w_end = self._now() + sec, time.monotonic() + max(5.0, sec * 20)
        while self._now() < t_end:
            if time.monotonic() > w_end:
                self.get_logger().warn("Gazebo pausado o muy lento"); break
            time.sleep(0.001)

    # ── Odometría ─────────────────────────────────────────────────────────────
    def _odom_cb(self, msg: Odometry):
        """
        ÚNICA fuente de verdad para el llenado de SegmentLog (ver CHANGELOG #1).
        Todas las listas de un segmento (t, vx/vy/wz ref y real, pos_err,
        x/y/yaw ref y real) se añaden juntas aquí, una vez por mensaje de
        /odom recibido, garantizando que todas queden siempre con la misma
        longitud. _drive()/_rotate() ya NO escriben directamente en slog.
        """
        q   = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))

        #CHANGELOG #7 — detección de volcadura (roll/pitch del chasis).
        # Antes solo se extraía yaw; sin roll/pitch el evaluador no podía
        # distinguir "no se movió porque el PID es excelente" de "no se movió
        # porque volcó" — ambos casos dan error de posición pequeño y podían
        # recibir buen fitness por error, contaminando silenciosamente al AG.
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x **2 + q.y **2)
        roll  = math.atan2(sinr_cosp, cosr_cosp)

        sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))) #clamp por seguridad de asin
        pitch = math.asin(sinp)

        vx  = msg.twist.twist.linear.x
        vy  = msg.twist.twist.linear.y
        wz  = msg.twist.twist.angular.z

        with self._lock:
            self._tipped   = (abs(roll) > ROLL_PITCH_TOL or
                              abs(pitch) > ROLL_PITCH_TOL)
            self._pose     = Pose2D(msg.pose.pose.position.x,
                                    msg.pose.pose.position.y, yaw)
            self._vel_real = (vx, vy, wz)

            if self._measuring:
                now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
                dt = now - self._last_odom_t
                if dt <= 0.0: dt = 0.001
                self._last_odom_t = now

                ex  = self._itae_target.x - self._pose.x
                ey  = self._itae_target.y - self._pose.y
                err = math.hypot(ex, ey)

                t_real = now - self._start_eval_t
                self._itae_accum += t_real * err * dt

                # CHANGELOG #10 — error de seguimiento de velocidad
                vrx, vry, vrw = self._current_vref
                self._verr[0] += ((vx - vrx) ** 2 + (vy - vry) ** 2) * dt
                self._verr[1] += (wz - vrw) ** 2 * dt
                self._verr[2] += dt

                x_ref   = self._itae_target.x
                y_ref   = self._itae_target.y
                yaw_ref = self._yaw_ref_live

                if self._seg_log is not None:
                    vref_x, vref_y, vref_wz = self._current_vref
                    # ── ÚNICA fuente de verdad: todo se añade aquí, junto y sincronizado ──
                    self._seg_log.t.append(t_real)
                    self._seg_log.vx_ref.append(vref_x)
                    self._seg_log.vy_ref.append(vref_y)
                    self._seg_log.wz_ref.append(vref_wz)
                    self._seg_log.vx_real.append(vx)
                    self._seg_log.vy_real.append(vy)
                    self._seg_log.wz_real.append(wz)
                    self._seg_log.pos_err.append(err)
                    self._seg_log.x_ref.append(x_ref)
                    self._seg_log.y_ref.append(y_ref)
                    self._seg_log.yaw_ref.append(yaw_ref)
                    self._seg_log.x_real.append(self._pose.x)
                    self._seg_log.y_real.append(self._pose.y)
                    self._seg_log.yaw_real.append(self._pose.yaw)
                    g = self._gt if self._gt is not None else (float('nan'),) * 6
                    self._seg_log.x_gt.append(g[0])
                    self._seg_log.y_gt.append(g[1])
                    self._seg_log.yaw_gt.append(g[2])
                    self._seg_log.vx_gt.append(g[3])
                    self._seg_log.vy_gt.append(g[4])
                    self._seg_log.wz_gt.append(g[5])

                msg_e = Float64(); msg_e.data = float(err)
                self._pub_err.publish(msg_e)

                vref_x2, vref_y2, _ = self._current_vref
                msg_vref  = Float64()
                msg_vreal = Float64()
                if abs(vref_x2) >= abs(vref_y2):
                    msg_vref.data, msg_vreal.data = float(vref_x2), float(vx)
                else:
                    msg_vref.data, msg_vreal.data = float(vref_y2), float(vy)
                self._pub_vref.publish(msg_vref)
                self._pub_vreal.publish(msg_vreal)

                m = Float64(); m.data = float(x_ref);        self._pub_x_ref.publish(m)
                m = Float64(); m.data = float(y_ref);        self._pub_y_ref.publish(m)
                m = Float64(); m.data = float(yaw_ref);      self._pub_yaw_ref.publish(m)
                m = Float64(); m.data = float(self._pose.x); self._pub_x_real.publish(m)
                m = Float64(); m.data = float(self._pose.y); self._pub_y_real.publish(m)
                m = Float64(); m.data = float(self._pose.yaw); self._pub_yaw_real.publish(m)

    def _get_pose(self) -> Pose2D:
        with self._lock: return self._pose.copy()

    def _gt_cb(self, msg: Odometry):
        """CHANGELOG #11 — pose y velocidad reales del chasis."""
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))
        roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x**2 + q.y**2))
        pitch = math.asin(max(-1.0, min(1.0, 2*(q.w*q.y - q.z*q.x))))
        t = msg.twist.twist
        with self._lock:
            self._gt = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                        t.linear.x, t.linear.y, t.angular.z)
            self._gt_msgs += 1
            # /odom solo trae yaw (roll = pitch = 0): la volcadura real se ve aquí
            self._tipped_gt = abs(roll) > ROLL_PITCH_TOL or abs(pitch) > ROLL_PITCH_TOL

    def _is_tipped(self) -> bool:
        with self._lock:
            return self._tipped or self._tipped_gt

    def _get_vel_real(self):
        with self._lock: return self._vel_real

    def _fix_origin(self):
        with self._lock: self._origin = self._pose.copy()

    def _pose_rel(self) -> Pose2D:
        with self._lock:
            return Pose2D(self._pose.x - self._origin.x,
                          self._pose.y - self._origin.y,
                          self._pose.yaw)

    def _start_itae(self, target: Pose2D, seg_log: SegmentLog = None):
        with self._lock:
            self._itae_target  = target.copy()
            self._itae_accum   = 0.0

            # Iniciar relojes
            self._start_eval_t = self._now()
            self._last_odom_t  = self._now()

            self._measuring    = True
            self._verr         = [0.0, 0.0, 0.0]
            self._seg_log      = seg_log
            self._yaw_ref_live = target.yaw

    def _stop_itae(self) -> float:
        with self._lock:
            self._measuring = False
            self._seg_log   = None
            T = self._verr[2]
            self._seg_vrms.append((math.sqrt(self._verr[0] / T), math.sqrt(self._verr[1] / T))
                                  if T > 0 else (0.0, 0.0))
            return self._itae_accum

    def _seg_vrms_lin(self) -> float:
        v = [r[0] for r in self._seg_vrms]
        return sum(v) / len(v) if v else 0.0

    def _vel_cost(self, angular=False) -> float:
        """CHANGELOG #10 — W_VEL·RMS medio de los segmentos de la prueba / REF."""
        if W_VEL <= 0.0 or not self._seg_vrms:
            return 0.0
        k = 1 if angular else 0
        rms = sum(v[k] for v in self._seg_vrms) / len(self._seg_vrms)
        return W_VEL * rms / (WZ_RMS_REF if angular else VEL_RMS_REF)

    # ── Reset de odometría ────────────────────────────────────────────────────
    def _reset_odometry(self):
        if not self._reset_odom_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(
                "Servicio /mecanum_odometry_node/reset_pose no disponible.")
            return

        fut = self._reset_odom_cli.call_async(Empty.Request())
        t0  = time.time()
        while not fut.done() and time.time() - t0 < 2.0:
            time.sleep(0.05)

        if fut.done():
            self.get_logger().info("Odometría reseteada a (0, 0, 90°).")
        else:
            self.get_logger().warn("Timeout esperando reset de odometría.")

    def _reset_controller(self):
        """Resetea integradores PID y filtro de motor de mecanum_kinematic_node."""
        if self._reset_ctrl_cli.wait_for_service(timeout_sec=2.0):
            fut = self._reset_ctrl_cli.call_async(Empty.Request())
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 2.0:
                time.sleep(0.05)
        else:
            self.get_logger().warn("reset_controller_state no disponible.")

    # ── Brazo Dofbot ──────────────────────────────────────────────────────────
    def _send_arm(self, positions: list, duration_sec: int = ARM_MOVE_DUR):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt  = JointTrajectoryPoint()
        pt.positions       = [float(v) for v in positions]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        msg.points.append(pt)
        self._arm_pub.publish(msg)

    def _send_grip(self, position: float, duration_sec: int = ARM_MOVE_DUR):
        msg = JointTrajectory()
        msg.joint_names = GRIP_JOINTS
        pt  = JointTrajectoryPoint()
        pt.positions       = [float(position)]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        msg.points.append(pt)
        self._grip_pub.publish(msg)

    def _wait_arm(self, duration_sec: float) -> bool:
        """Espera duration_sec mientras self._arm_active siga activo.
        Devuelve False si el hilo debe detenerse anticipadamente."""
        t0 = self._now()
        while self._arm_active and self._now() - t0 < duration_sec:
            self._sleep(0.05)
        return self._arm_active

    def _arm_loop(self):
        self.get_logger().info("[Brazo] hilo iniciado — pick & place lado a lado")
        side = "left"   # primer ciclo: recoge del lado izquierdo, deja a la derecha

        while self._arm_active:
            pick_pose  = ARM_PICK_LEFT  if side == "left" else ARM_PICK_RIGHT
            place_pose = ARM_PICK_RIGHT if side == "left" else ARM_PICK_LEFT

            # 1. Ir a recoger, pinza abierta
            self._send_arm(pick_pose)
            self._send_grip(GRIP_OPEN)
            if not self._wait_arm(ARM_MOVE_DUR + ARM_HOLD_DUR): break

            # 2. Cerrar pinza (tomar el objeto)
            self._send_grip(GRIP_CLOSED)
            if not self._wait_arm(ARM_HOLD_DUR): break

            # 3. Transitar por HOME (evita arrastrar el objeto al cruzar)
            self._send_arm(ARM_HOME)
            if not self._wait_arm(ARM_MOVE_DUR + ARM_HOLD_DUR): break

            # 4. Ir al lado opuesto a depositar
            self._send_arm(place_pose)
            if not self._wait_arm(ARM_MOVE_DUR + ARM_HOLD_DUR): break

            # 5. Soltar el objeto
            self._send_grip(GRIP_OPEN)
            if not self._wait_arm(ARM_HOLD_DUR): break

            # 6. Volver a HOME antes de alternar de lado
            self._send_arm(ARM_HOME)
            if not self._wait_arm(ARM_MOVE_DUR + ARM_HOLD_DUR): break

            side = "right" if side == "left" else "left"   # alterna — lado a lado

        self._send_arm(ARM_HOME)
        self._send_grip(GRIP_OPEN)
        self.get_logger().info("[Brazo] hilo detenido → HOME")

    def _start_arm(self):
        self._arm_active  = True
        self._arm_thread  = threading.Thread(target=self._arm_loop, daemon=True)
        self._arm_thread.start()

    def _stop_arm(self):
        self._arm_active = False
        if hasattr(self, '_arm_thread'):
            self._arm_thread.join(timeout=ARM_MOVE_DUR + 1.0)

    # ── cmd_vel ───────────────────────────────────────────────────────────────
    def _send(self, vx=0.0, vy=0.0, wz=0.0):
        with self._lock:
            self._current_vref = (vx, vy, wz)
        msg = Twist()
        msg.linear.x  = float(vx)
        msg.linear.y  = float(vy)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _stop(self): self._send()

    # ── Teleport ──────────────────────────────────────────────────────────────
    def _teleport(self):
        self._stop()
        # CHANGELOG #10 — frenar la planta del motor ANTES de teletransportar. Sin
        # esto, el filtro de primer orden (tau≈0.58 s) seguía moviendo las ruedas
        # con la velocidad del último segmento y el robot rodaba 4-6 cm desde el
        # punto de teleport antes de fijar el origen de la siguiente prueba.
        self._reset_controller()
        self._sleep(0.15)
        self._seg_vrms = []
        self._seg_slip = []
        done = False
        if self._tp_cli.wait_for_service(timeout_sec=2.0):
            req = SetEntityPose.Request()
            req.entity.name = ROBOT_NAME
            req.entity.type = Entity.MODEL
            req.pose = Pose()
            req.pose.position    = Point(x=0.0, y=0.0, z=0.05)
            # yaw = π/2  →  quaternion (z=sin(π/4), w=cos(π/4))
            req.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.7071068, w=0.7071068)
            fut = self._tp_cli.call_async(req)
            t0  = time.time()
            while not fut.done() and time.time() - t0 < 3.0:
                time.sleep(0.05)
            done = fut.done() and fut.result() is not None

        if not done:
            rs = (f'name: "{ROBOT_NAME}", '
                f'position: {{x:0,y:0,z:0.05}}, '
                f'orientation: {{x:0,y:0,z:0.7071068,w:0.7071068}}')
            try:
                subprocess.run(
                    ["gz", "service", "-s", f"/world/{WORLD_NAME}/set_pose",
                    "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "2000", "--req", rs],
                    check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            except subprocess.CalledProcessError as e:
                self.get_logger().error(f"Teleport gz falló: {e.stderr.decode()}")

        self._sleep(0.80)

        # ORDEN CORREGIDO: resetear ANTES de fijar el origen, no después.
        self._reset_odometry()
        self._reset_controller()
        self._sleep(0.10)            # deja llegar al menos un /odom ya en cero
        self._fix_origin()

    # ── Primitivas de movimiento ──────────────────────────────────────────────
    def _drive(self, dist_m: float, axis: str, vx=0.0, vy=0.0,
               timeout=TIMEOUT_MOVE, seg_name="") -> tuple:
        p0 = self._get_pose()

        if axis == "x":
            target = Pose2D(p0.x + math.cos(p0.yaw) * dist_m,
                             p0.y + math.sin(p0.yaw) * dist_m, p0.yaw)
        else:
            target = Pose2D(p0.x - math.sin(p0.yaw) * dist_m,
                             p0.y + math.cos(p0.yaw) * dist_m, p0.yaw)

        slog = SegmentLog(name=seg_name)
        self._start_itae(target, slog)

        t0 = self._now()
        ok = False
        aborted = False

        while self._now() - t0 < timeout:
            if self._is_tipped():
                self.get_logger().warn("Aborto temprano — robot volcado")
                break
            
            p = self._get_pose()
            dx = p.x - p0.x
            dy = p.y - p0.y

            if axis == "x":
                traveled = dx * math.cos(p0.yaw) + dy * math.sin(p0.yaw)
            else:
                traveled = -dx * math.sin(p0.yaw) + dy * math.cos(p0.yaw)

            lateral_dev = math.hypot(dx, dy) - abs(traveled)

            if abs(lateral_dev) > MAX_POS_ERROR_ABORT:
                self.get_logger().warn(
                    f"Aborto temprano — deriva lateral {lateral_dev:.2f}m")
                aborted = True
                break

            if abs(traveled) >= abs(dist_m) - POS_TOL:
                ok = True
                break

            if abs(traveled) > abs(dist_m) + 0.12:
                self.get_logger().warn(
                    f"Overshoot ({traveled:.2f}m) — freno emergencia.")
                break

            self._send(vx=vx, vy=vy)
            self._sleep(CTRL_DT)

        self._stop()
        itae = self._stop_itae()
        elapsed = self._now() - t0
        # CHANGELOG #11 — razón v_real/v_cmd en régimen (odom y ground truth)
        self._seg_slip.append(_slip_from_seg(
            slog, "vx" if axis == "x" else "vy", abs(vx if axis == "x" else vy)))
        self._sleep(SETTLE_TIME)

        ok_final = ok and not aborted
        return itae, elapsed, ok_final, slog


    def _rotate(self, angle_rad: float, timeout=TIMEOUT_ROT, seg_name="") -> tuple:
        p0       = self._get_pose()
        goal_yaw = p0.yaw + angle_rad
        sign     = math.copysign(1.0, angle_rad)
        t0, ok   = self._now(), False

        target = Pose2D(p0.x, p0.y, goal_yaw)
        slog   = SegmentLog(name=seg_name) if seg_name else None
        self._start_itae(target, slog)

        while self._now()-t0 < timeout:
            if self._is_tipped():
                self.get_logger().warn("Aborto temprano — robot volcado")
                break
            
            p    = self._get_pose()
            diff = (goal_yaw - p.yaw + math.pi) % (2*math.pi) - math.pi
            if abs(diff) <= YAW_TOL:
                ok = True; break

            wz = sign * max(0.15, min(WZ_REF, abs(diff)*1.5))

            t_rel    = self._now() - t0
            est_total = max(abs(angle_rad) / WZ_REF, 1e-3)
            frac      = min(1.0, t_rel / est_total)
            with self._lock:
                self._yaw_ref_live = p0.yaw + angle_rad * frac
                self._current_vref = (0.0, 0.0, wz)

            # CHANGELOG #1 — ya NO se toca slog aquí, lo llena _odom_cb
            self._send(wz=wz)
            self._sleep(CTRL_DT)

        self._stop()
        with self._lock:
            self._yaw_ref_live = goal_yaw
        self._stop_itae()
        self._seg_slip.append(_slip_from_seg(slog, "wz", WZ_REF))   # CHANGELOG #11

        p       = self._get_pose()
        diff    = (goal_yaw - p.yaw + math.pi) % (2*math.pi) - math.pi
        elapsed = self._now() - t0
        self._sleep(SETTLE_TIME)
        return abs(diff), ok, slog, elapsed

    # ── PID ───────────────────────────────────────────────────────────────────
    def _set_pid(self, kp, ki, kd):
        if not self._pid_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("mecanum_kinematic_node no disponible")
            return
        def _p(n, v):
            return Parameter(name=n,
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                     double_value=float(v)))
        req = SetParameters.Request()
        req.parameters = [_p("kp",kp), _p("ki",ki), _p("kd",kd)]
        fut = self._pid_cli.call_async(req)
        t0  = time.time()
        while not fut.done() and time.time()-t0 < 3.0:
            time.sleep(0.05)

    # ══════════════════════════════════════════════════════════════════════════
    # PRUEBA 1 — Línea recta frontal: adelante y atrás
    # ══════════════════════════════════════════════════════════════════════════
    def _run_test1(self, record=False):
        self.get_logger().info("── P1: línea recta adelante-atrás ──")
        self._teleport()

        self._sleep(TIP_SETTLE_WAIT)   # espera a que el robot se estabilice tras el teleport    
        if self._is_tipped():
            self.get_logger().warn("P1: robot volcado tras el teleport — prueba abortada.")
            return PENALTY_TO, []

        self._start_arm()
        # CHANGELOG #2 — try/finally: garantiza _stop_arm() aunque _drive()
        # lance una excepción a mitad de la prueba.
        try:
            i1, t1, ok1, s1 = self._drive( DIST_X, "x", vx=+VX_REF, seg_name="P1_adelante")
            i2, t2, ok2, s2 = self._drive(-DIST_X, "x", vx=-VX_REF, seg_name="P1_atras")
        finally:
            self._stop_arm()

        rel   = self._pose_rel()
        err_f = math.hypot(rel.x, rel.y)

        ITAE_REF = 0.05
        TIME_REF = 2 * DIST_X / VX_REF
        cost = (0.60*(i1+i2)/ITAE_REF + 0.30*(t1+t2)/TIME_REF
              + 0.10*err_f/POS_TOL) + self._vel_cost()
        if not ok1 or not ok2: cost += PENALTY_TO

        self.get_logger().info(
            f"   ITAE={i1+i2:.4f} t={t1+t2:.1f}s err_f={err_f:.3f}m "
            f"v_rms={self._seg_vrms_lin():.3f}m/s cost={cost:.4f}")
        return cost, ([s1, s2] if record else [])

    # ══════════════════════════════════════════════════════════════════════════
    # PRUEBA 2 — Rotación pura: gira +90° y luego -90° (ida y vuelta)
    # ══════════════════════════════════════════════════════════════════════════
    # Sustituye a la prueba lateral original (retirada por limitación física
    # de las mallas de las ruedas mecanum: no hay deslizamiento lateral real
    # en Gazebo aunque el giro de cada rueda y la odometría sí son correctos).
    # Esta prueba valida exclusivamente el modo de rotación pura del PID,
    # que sí se comporta de forma fiable en la simulación actual.
    # ══════════════════════════════════════════════════════════════════════════
    def _run_test2(self, record=False):
        self.get_logger().info("── P2: rotación pura +90°/-90° ──")
        self._teleport()
        self._sleep(TIP_SETTLE_WAIT)   # espera a que el robot se estabilice tras el teleport    
        if self._is_tipped():
            self.get_logger().warn("P2: robot volcado tras el teleport — prueba abortada.")
            return PENALTY_TO, []

        self._start_arm()
        try:
            err1, ok1, s1, t1 = self._rotate(+ROT_ANGLE, seg_name="P2_giro_antihorario")
            err2, ok2, s2, t2 = self._rotate(-ROT_ANGLE, seg_name="P2_giro_horario")
        finally:
            self._stop_arm()

        rel   = self._pose_rel()
        err_f = math.hypot(rel.x, rel.y)

        TIME_REF = 2 * ROT_ANGLE / WZ_REF

        cost = (0.55*(err1+err2)/(2*YAW_TOL) + 0.25*(t1+t2)/TIME_REF
              + 0.20*err_f/POS_TOL) + self._vel_cost(angular=True)
        if not ok1 or not ok2: cost += PENALTY_TO

        self.get_logger().info(
            f"   err_yaw1={math.degrees(err1):.1f}° err_yaw2={math.degrees(err2):.1f}° "
            f"t={t1+t2:.1f}s err_f={err_f:.3f}m cost={cost:.4f}")
        return cost, ([s1, s2] if record else [])

    # ══════════════════════════════════════════════════════════════════════════
    # PRUEBA 3 — Combinada: avance + giro −90° + avance de frente
    # ══════════════════════════════════════════════════════════════════════════
    def _run_test3(self, record=False):
        self.get_logger().info("── P3: avance + giro + regreso de frente ──")
        self._teleport()
        self._sleep(TIP_SETTLE_WAIT)   # espera a que el robot se estabilice tras el teleport    
        if self._is_tipped():
            self.get_logger().warn("P3: robot volcado tras el teleport — prueba abortada.")
            return PENALTY_TO, []
        self._start_arm()
        try:
            i1, t1, ok1, s1   = self._drive(DIST_X, "x", vx=+VX_REF, seg_name="P3_adelante")
            err_yaw, ok_rot, s_rot, t_rot = self._rotate(-ROT_ANGLE, seg_name="P3_giro")
            i2, t2, ok2, s2   = self._drive(DIST_RETURN, "x", vx=+VX_REF, seg_name="P3_regreso")
        finally:
            self._stop_arm()
        
        # Antes del cálculo de err_f
        esperado_x = DIST_RETURN
        esperado_y = DIST_X 
        rel   = self._pose_rel()
        err_f = math.hypot(rel.x - esperado_x, rel.y - esperado_y)
        
        ITAE_REF = 0.08
        TIME_REF = (DIST_X/VX_REF) + (ROT_ANGLE/WZ_REF) + (DIST_RETURN/VX_REF)

        cost = (0.45*(i1+i2)/ITAE_REF + 0.20*(t1+t2)/TIME_REF
              + 0.15*err_yaw/YAW_TOL + 0.20*err_f/POS_TOL) + self._vel_cost()
        if not ok1 or not ok2 or not ok_rot: cost += PENALTY_TO

        self.get_logger().info(
            f"   ITAE={i1+i2:.4f} t={t1+t2:.1f}s "
            f"err_yaw={math.degrees(err_yaw):.1f}° err_f={err_f:.3f}m cost={cost:.4f}")

        segs = [s1, s_rot, s2] if record else []
        return cost, segs
    
    # ══════════════════════════════════════════════════════════════════════════
    # PRUEBA 4 — Linea Recta Lateral: izquierda y derecha
    # ══════════════════════════════════════════════════════════════════════════
    def _run_test4(self, record=False):
        self.get_logger().info("── P4: línea recta izquierda-derecha ──")
        self._teleport()

        self._sleep(TIP_SETTLE_WAIT)   # espera a que el robot se estabilice tras el teleport    
        if self._is_tipped():
            self.get_logger().warn("P4: robot volcado tras el teleport — prueba abortada.")
            return PENALTY_TO, []

        self._start_arm()
        try:
            i1, t1, ok1, s1 = self._drive( DIST_Y, "y", vy=+VY_REF, seg_name="P4_izquierda")
            i2, t2, ok2, s2 = self._drive(-DIST_Y, "y", vy=-VY_REF, seg_name="P4_derecha")
        finally:
            self._stop_arm()

        rel   = self._pose_rel()
        err_f = math.hypot(rel.x, rel.y)

        ITAE_REF = 0.05
        TIME_REF = 2 * DIST_Y / VY_REF
        cost = (0.60*(i1+i2)/ITAE_REF + 0.30*(t1+t2)/TIME_REF
              + 0.10*err_f/POS_TOL) + self._vel_cost()
        if not ok1 or not ok2: cost += PENALTY_TO

        self.get_logger().info(
            f"   ITAE={i1+i2:.4f} t={t1+t2:.1f}s err_f={err_f:.3f}m "
            f"v_rms={self._seg_vrms_lin():.3f}m/s cost={cost:.4f}")
        return cost, ([s1, s2] if record else [])

    # ── Reintentos si la metrica es invalida ──────────────────────────────────
    def _gated(self, run_fn, max_attempts=None):
        """Ejecuta run_fn y la repite mientras el RTF medio sea < RTF_MIN.
        max_attempts=None  -> reintenta indefinidamente (record_best, ZN).
        max_attempts=N     -> tras N intentos fallidos con las MISMAS ganancias
                              lanza RTFExhausted (CHANGELOG #7); quien llama
                              decide qué controlador evaluar en su lugar.
        """
        attempt = 0
        while True:
            attempt += 1
            self._rtf.begin()
            result = run_fn()
            mean, mn = self._rtf.end()
            if mean >= RTF_MIN:
                return result, mean, mn, attempt - 1

            self.get_logger().warn(
                f"[RTF] {mean:.2f} (min {mn:.2f}) < {RTF_MIN}: "
                f"evaluación descartada, intento {attempt}"
                f"/{max_attempts if max_attempts is not None else '∞'}")
            if max_attempts is not None and attempt >= max_attempts:
                raise RTFExhausted(
                    f"RTF < {RTF_MIN} en {attempt} intentos consecutivos "
                    f"(último RTF={mean:.2f})")
            time.sleep(2.0)

    # ── Evaluación ────────────────────────────────────────────────────────────
    def evaluate(self, individual, max_attempts=None) -> tuple:
        kp, ki, kd = individual

        # --- IMPLEMENTACIÓN DEL CHANGELOG 6 ---
        elapsed = time.time() - self._eval_start_time
        m, s = divmod(int(elapsed), 60)
        h, m = divmod(m, 60)
        
        self.get_logger().info(
            f"=== [Progreso AG] Tiempo: {h:02d}:{m:02d}:{s:02d} | "
            f"Ronda: {self._current_round} | "
            f"Gen: {self._current_gen}/{N_GEN} | "
            f"Ind: {self._current_idx + 1}/{POP_SIZE} ==="
        )
        # --------------------------------------

        self.get_logger().info(f"[AG] Kp={kp:.3f} Ki={ki:.3f} Kd={kd:.3f}")

        def _battery():
            self._set_pid(kp, ki, kd)
            costs, slip = [], {}
            for name, fn in (("P1", self._run_test1), ("P2", self._run_test2),
                             ("P3", self._run_test3), ("P4", self._run_test4)):
                costs.append(fn()[0])
                slip[name] = self._test_slip()     # CHANGELOG #11
            self._slip_current = slip
            return tuple(costs)

        # Si _gated lanza RTFExhausted, _current_idx NO se incrementa (CHANGELOG #7).
        (c1, c2, c3, c4), rtf_mean, rtf_min, retries = self._gated(
            _battery, max_attempts=max_attempts)
        fitness = W1*c1 + W2*c2 + W3*c3 + W4*c4

        ilog = IndividualLog(
            gen=self._current_gen, idx=self._current_idx,
            kp=kp, ki=ki, kd=kd,
            cost_p1=c1, cost_p2=c2, cost_p3=c3, cost_p4=c4, fitness=fitness,
            rtf_mean=rtf_mean, rtf_min=rtf_min, retries=retries,
            round=self._current_round, slip=self._slip_current)
        self._all_individuals.append(ilog)
        self._current_idx += 1

        self.get_logger().info(
            f"[AG] P1={c1:.4f} P2={c2:.4f} P3={c3:.4f} P4={c4:.4f} fit={fitness:.5f} "
            f"RTF={rtf_mean:.2f} (min {rtf_min:.2f}) retries={retries}")
        return (fitness,)

    def record_best(self, best_ind):
        kp, ki, kd = best_ind
        self.get_logger().info(
            f"[AG] Grabando mejor: Kp={kp:.3f} Ki={ki:.3f} Kd={kd:.3f}")

        def _battery():
            self._set_pid(kp, ki, kd)
            slip, segs = {}, []
            for name, fn in (("P1", self._run_test1), ("P2", self._run_test2),
                             ("P3", self._run_test3), ("P4", self._run_test4)):
                cost, sg = fn(record=True)
                segs.append(sg)
                slip[name] = self._test_slip()     # CHANGELOG #11
                self._best_costs[name] = cost
            self._best_slip = slip
            return tuple(segs)
        self._best_costs = {}
        (segs1, segs2, segs3, segs4), *_ = self._gated(_battery)   # sin límite de intentos
        return segs1, segs2, segs3, segs4

    def _test_slip(self) -> dict:
        """CHANGELOG #11 — promedio por componente de las razones de los
        segmentos de la prueba recién corrida: {"vx": {"odom":…, "gt":…}, …}."""
        out = {}
        for item in self._seg_slip:
            if item is None:
                continue
            comp, r_odom, r_gt = item
            d = out.setdefault(comp, {"odom": [], "gt": []})
            d["odom"].append(r_odom)
            if r_gt is not None:
                d["gt"].append(r_gt)
        return {c: {"odom": sum(v["odom"]) / len(v["odom"]),
                    "gt": (sum(v["gt"]) / len(v["gt"])) if v["gt"] else None}
                for c, v in out.items()}

def _has_gt(seg, attr):
    v = getattr(seg, attr, [])
    return len(v) == len(seg.t) and any(math.isfinite(x) for x in v)


def _slip_from_seg(seg, comp, ref):
    """CHANGELOG #11 — razón v_real/v_cmd de un segmento, en régimen: muestras
    con la referencia completa (|ref| = ref) y, de ellas, la 2a mitad. Devuelve
    (comp, razón con /odom, razón con ground truth o None)."""
    if seg is None or ref <= 0:
        return None
    refs, real, gt = (getattr(seg, comp + k) for k in ("_ref", "_real", "_gt"))
    idx = [i for i, r in enumerate(refs) if abs(abs(r) - ref) < 1e-6]
    if len(idx) < 4:
        return None
    idx = idx[len(idx) // 2:]
    sgn = 1.0 if refs[idx[0]] > 0 else -1.0
    r_odom = sum(sgn * real[i] for i in idx) / len(idx) / ref
    g = [sgn * gt[i] for i in idx if i < len(gt) and math.isfinite(gt[i])]
    return comp, r_odom, (sum(g) / len(g) / ref if g else None)


# ══════════════════════════════════════════════════════════════════════════════
# CHANGELOG #11 — entorno y recursos computacionales
# ══════════════════════════════════════════════════════════════════════════════
class _ResourceSampler:
    """Muestrea cada 2 s de PARED la CPU y la RAM del sistema (psutil, si está)
    y la carga media. En ROS real, Gazebo/MuJoCo corren en otros procesos: por
    eso se mide el sistema completo además del proceso del AG."""

    def __init__(self, period=2.0):
        self.period, self.cpu, self.ram, self.load = period, [], [], []
        self._stop = False
        try:
            import psutil
            psutil.cpu_percent(None)
            self._ps = psutil
        except ImportError:
            self._ps = None
        _wall_threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop:
            _wall_time.sleep(self.period)
            if self._ps is not None:
                self.cpu.append(self._ps.cpu_percent(None))
                self.ram.append(self._ps.virtual_memory().used / 2**30)
            try:
                self.load.append(os.getloadavg()[0])
            except OSError:
                pass

    def stop(self):
        self._stop = True


def _cpu_model():
    try:
        with open("/proc/cpuinfo") as f:
            for line in f:
                if line.startswith("model name"):
                    return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or None


def _environment(node):
    """Simulador, modo y versiones (se guardan en el JSON)."""
    cli = node.create_client(Empty, "/mujoco_bridge_node/reset")
    sim = "mujoco" if cli.wait_for_service(timeout_sec=1.0) else "gazebo"
    env = {"simulador": sim, "modo": MODO, "semilla": SEED,
           "ros_distro": os.environ.get("ROS_DISTRO"),
           "python": platform.python_version(), "os": platform.platform(),
           "ground_truth_topic": GT_TOPIC}
    try:
        import deap
        env["deap"] = deap.__version__
    except Exception:
        pass
    if sim == "mujoco":
        try:
            import mujoco
            env["mujoco"] = mujoco.__version__
        except Exception:
            env["mujoco"] = None
    else:
        try:
            out = subprocess.run(["gz", "sim", "--versions"], capture_output=True,
                                 text=True, timeout=10)
            env["gazebo"] = (out.stdout or out.stderr).strip().splitlines()[-1]
        except Exception:
            env["gazebo"] = None
    return env


def _resources(node, t_wall0, t_sim0, ru0, sampler):
    """Tiempo total de simulación y recursos usados desde t_wall0."""
    wall = _wall_time.time() - t_wall0
    sim_t = node._now() - t_sim0
    ru = resource.getrusage(resource.RUSAGE_SELF)
    ruc = resource.getrusage(resource.RUSAGE_CHILDREN)
    n_eval = len(node._all_individuals)
    retries = sum(i.retries for i in node._all_individuals)
    mean = lambda v: (sum(v) / len(v)) if v else None
    try:
        import psutil
        ram_total = psutil.virtual_memory().total / 2**30
    except ImportError:
        ram_total = None
    return {
        "tiempo_simulacion_s": sim_t,
        "tiempo_pared_s": wall,
        "rtf_global": (sim_t / wall) if wall > 0 else None,
        "cpu_proceso_ag_s": ru.ru_utime + ru.ru_stime - ru0[0],
        "cpu_procesos_hijos_s": ruc.ru_utime + ruc.ru_stime - ru0[1],
        "ram_max_proceso_ag_mb": ru.ru_maxrss / 1024.0,
        "cpu_sistema_pct_medio": mean(sampler.cpu),
        "cpu_sistema_pct_max": max(sampler.cpu) if sampler.cpu else None,
        "ram_sistema_max_gb": max(sampler.ram) if sampler.ram else None,
        "carga_media_1min_max": max(sampler.load) if sampler.load else None,
        "n_nucleos": os.cpu_count(),
        "cpu_modelo": _cpu_model(),
        "ram_total_gb": ram_total,
        "evaluaciones": {
            "validas": n_eval,
            "repetidas_por_rtf": retries,
            "descartadas_por_rtf": len(node._discarded),
            "total_baterias_corridas": n_eval + retries + RTF_MAX_RETRIES * len(node._discarded),
        },
        "s_sim_por_evaluacion_valida": (sim_t / n_eval) if n_eval else None,
        "s_pared_por_evaluacion_valida": (wall / n_eval) if n_eval else None,
        "nota": ("cpu_proceso_ag_s es solo el proceso del AG; en ROS 2 el simulador "
                 "corre aparte (ver cpu_sistema_*). En modo lockstep todo es un proceso."),
    }


def _log_resources(node, rec):
    ev = rec["evaluaciones"]
    node.get_logger().info(
        f"Tiempo de simulación total: {rec['tiempo_simulacion_s']:.1f} s | pared: "
        f"{rec['tiempo_pared_s']:.1f} s | RTF global: {rec['rtf_global']:.2f} | "
        f"CPU del proceso AG: {rec['cpu_proceso_ag_s']:.1f} s")
    node.get_logger().info(
        f"Evaluaciones válidas: {ev['validas']} | repetidas por RTF: "
        f"{ev['repetidas_por_rtf']} | descartadas por RTF: {ev['descartadas_por_rtf']}")


def _individual_dict(i):
    return {"round": i.round, "gen": i.gen, "idx": i.idx,
            "kp": i.kp, "ki": i.ki, "kd": i.kd,
            "cost_p1": i.cost_p1, "cost_p2": i.cost_p2,
            "cost_p3": i.cost_p3, "cost_p4": i.cost_p4, "fitness": i.fitness,
            "rtf_mean": i.rtf_mean, "rtf_min": i.rtf_min, "retries": i.retries,
            "slip": i.slip}


def _run_configs(node, t_wall0, t_sim0, ru0, sampler, env):
    """CHANGELOG #11 — evalúa las configuraciones de CONFIGS_CSV, CONFIG_REPS
    veces cada una (repeticiones intercaladas). Antes de cada batería espera un
    tiempo aleatorio < CTRL_DT para variar la fase de los relojes, como ocurre
    de forma natural en ROS 2."""
    configs = []
    with open(CONFIGS_CSV) as f:
        for line in f:
            parts = [p.strip() for p in line.split(",")]
            if not parts or not parts[0] or parts[0].startswith("#"):
                continue
            try:
                kp, ki, kd = (float(v) for v in parts[:3])
            except ValueError:
                continue                     # encabezado
            name = parts[3] if len(parts) > 3 and parts[3] else f"{kp}/{ki}/{kd}"
            configs.append((name, kp, ki, kd))
    node.get_logger().info(
        f"Modo configuraciones: {len(configs)} configuraciones x {CONFIG_REPS} repeticiones")
    runs = []
    for rep in range(CONFIG_REPS):
        for name, kp, ki, kd in configs:
            node._sleep(random.uniform(0.0, CTRL_DT))
            node.evaluate([kp, ki, kd])
            il = node._all_individuals[-1]
            d = _individual_dict(il)
            d.update({"config": name, "rep": rep})
            runs.append(d)
    rec = _resources(node, t_wall0, t_sim0, ru0, sampler)
    sampler.stop()
    summary = []
    for name, kp, ki, kd in configs:
        fits = [r["fitness"] for r in runs if r["config"] == name]
        m = sum(fits) / len(fits)
        sd = math.sqrt(sum((x - m) ** 2 for x in fits) / (len(fits) - 1)) if len(fits) > 1 else 0.0
        summary.append({"config": name, "kp": kp, "ki": ki, "kd": kd,
                        "fitness_media": m, "fitness_desv": sd, "n": len(fits)})
    out = {"entorno": env, "recursos": rec, "config_reps": CONFIG_REPS,
           "weights": {"P1": W1, "P2": W2, "P3": W3, "P4": W4}, "w_vel": W_VEL,
           "resumen": summary, "corridas": runs}
    path = os.path.abspath(OUT_CONFIGS)
    with open(path, "w") as f:
        json.dump(out, f, indent=2)
    _log_resources(node, rec)
    node.get_logger().info(f"JSON guardado en {path}")


# ══════════════════════════════════════════════════════════════════════════════
# Gráficas (matplotlib + plotly)
# ══════════════════════════════════════════════════════════════════════════════
def _build_plots(gen_logs, all_inds, segs1, segs2, segs3, segs4,
                 best_kp, best_ki, best_kd):

    gens     = [g.gen      for g in gen_logs]
    min_fit  = [g.min_fit  for g in gen_logs]
    mean_fit = [g.mean_fit for g in gen_logs]
    max_fit  = [g.max_fit  for g in gen_logs]
    best_kps = [g.best_kp  for g in gen_logs]
    best_kis = [g.best_ki  for g in gen_logs]
    best_kds = [g.best_kd  for g in gen_logs]
    all_kp   = [i.kp       for i in all_inds]
    all_ki   = [i.ki       for i in all_inds]
    all_fit  = [i.fitness  for i in all_inds]

    # ── PNG ──────────────────────────────────────────────────────────────────
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import matplotlib.gridspec as gridspec

        fig = plt.figure(figsize=(18, 22))
        fig.suptitle("AG — Sintonización PID base mecanum\n"
                     f"Mejor: Kp={best_kp:.4f}  Ki={best_ki:.4f}  Kd={best_kd:.4f}",
                     fontsize=13, fontweight="bold")
        gs = gridspec.GridSpec(5, 2, figure=fig, hspace=0.55, wspace=0.35)

        ax1 = fig.add_subplot(gs[0, 0])
        ax1.plot(gens, min_fit,  "g-o", ms=5, lw=1.8, label="min")
        ax1.plot(gens, mean_fit, "b-s", ms=5, lw=1.8, label="media")
        ax1.plot(gens, max_fit,  "r-^", ms=5, lw=1.8, label="max")
        ax1.fill_between(gens, min_fit, max_fit, alpha=0.12, color="blue")
        ax1.set_title("Evolución del fitness"); ax1.set_xlabel("Generación (acumulada entre rondas)")
        ax1.set_ylabel("Fitness"); ax1.legend(fontsize=8); ax1.grid(True, alpha=0.3)
        # CHANGELOG #10 — cada ronda empieza con población nueva y su propio
        # HallOfFame: su 1a generación sube de forma natural. Se marca el inicio.
        round_starts = [g.gen for i, g in enumerate(gen_logs)
                        if i > 0 and g.round != gen_logs[i - 1].round]
        for gx in round_starts:
            ax1.axvline(gx - 0.5, color="gray", ls="--", lw=1)
            ax1.text(gx - 0.45, ax1.get_ylim()[1], " nueva ronda", fontsize=7,
                     va="top", color="gray")

        ax2 = fig.add_subplot(gs[0, 1])
        ax2.plot(gens, best_kps, "r-o", ms=5, lw=1.8, label="Kp")
        ax2.plot(gens, best_kis, "g-s", ms=5, lw=1.8, label="Ki")
        ax2.plot(gens, best_kds, "b-^", ms=5, lw=1.8, label="Kd")
        ax2.set_title("Ganancias del mejor por generación")
        ax2.set_xlabel("Generación"); ax2.set_ylabel("Ganancia")
        ax2.legend(fontsize=8); ax2.grid(True, alpha=0.3)
        for gx in round_starts:
            ax2.axvline(gx - 0.5, color="gray", ls="--", lw=1)

        ax3 = fig.add_subplot(gs[1, 0])
        ax3_has_data = False
        for seg in segs1:
            if seg.t and len(seg.t) == len(seg.vx_real):
                ax3.plot(seg.t, seg.vx_ref,  "--", lw=1.5, label=f"{seg.name} ref",  alpha=0.8)
                ax3.plot(seg.t, seg.vx_real, "-",  lw=1.5, label=f"{seg.name} encoders")
                if _has_gt(seg, "vx_gt"):   # CHANGELOG #11 — velocidad real del chasis
                    ax3.plot(seg.t, seg.vx_gt, ":", lw=1.8, label=f"{seg.name} ground truth")
                ax3_has_data = True
        ax3.set_title("P1 — vx"); ax3.set_xlabel("t (s)"); ax3.set_ylabel("vx (m/s)")
        if ax3_has_data: ax3.legend(fontsize=7)
        ax3.grid(True, alpha=0.3)

        ax4 = fig.add_subplot(gs[1, 1])
        ax4_has_data = False
        for seg in segs2:
            if seg.t and len(seg.t) == len(seg.wz_real):
                ax4.plot(seg.t, seg.wz_ref,  "--", lw=1.5, label=f"{seg.name} ref",  alpha=0.8)
                ax4.plot(seg.t, seg.wz_real, "-",  lw=1.5, label=f"{seg.name} real")
                ax4_has_data = True
        ax4.set_title("P2 — wz (rotación pura)"); ax4.set_xlabel("t (s)"); ax4.set_ylabel("wz (rad/s)")
        if ax4_has_data: ax4.legend(fontsize=7)
        ax4.grid(True, alpha=0.3)

        ax5 = fig.add_subplot(gs[2, 0])
        for seg in segs3:
            if seg.t and len(seg.t) == len(seg.pos_err):
                ax5.plot(seg.t, seg.pos_err, "-", lw=1.5, label=seg.name)
        ax5.axhline(POS_TOL, color="r", ls=":", lw=1.2, label=f"tol={POS_TOL}m")
        ax5.set_title("P3 — error de posición"); ax5.set_xlabel("t (s)")
        ax5.set_ylabel("|err| (m)"); ax5.legend(fontsize=7); ax5.grid(True, alpha=0.3)

        ax10 = fig.add_subplot(gs[2, 1])
        ax10_has_data = False
        for seg in segs4 or []:
            if seg.t and len(seg.t) == len(seg.vy_real):
                ax10.plot(seg.t, seg.vy_ref,  "--", lw=1.5, label=f"{seg.name} ref", alpha=0.8)
                ax10.plot(seg.t, seg.vy_real, "-",  lw=1.5, label=f"{seg.name} encoders")
                if _has_gt(seg, "vy_gt"):   # CHANGELOG #11
                    ax10.plot(seg.t, seg.vy_gt, ":", lw=1.8, label=f"{seg.name} ground truth")
                ax10_has_data = True
        ax10.set_title("P4 — vy (lateral)"); ax10.set_xlabel("t (s)"); ax10.set_ylabel("vy (m/s)")
        if ax10_has_data: ax10.legend(fontsize=7)
        ax10.grid(True, alpha=0.3)

        ax6  = fig.add_subplot(gs[3, 0])
        scat = ax6.scatter(all_kp, all_ki, c=all_fit, cmap="viridis_r",
                           s=35, alpha=0.75, edgecolors="none")
        plt.colorbar(scat, ax=ax6, label="Fitness")
        ax6.scatter([best_kp], [best_ki], marker="*", s=200, c="red",
                    zorder=5, label="mejor")
        ax6.set_title("Distribución Kp–Ki"); ax6.set_xlabel("Kp")
        ax6.set_ylabel("Ki"); ax6.legend(fontsize=8); ax6.grid(True, alpha=0.3)


        # ── Pose deseada vs obtenida: x(t), y(t), yaw(t) ────────────────────────
        # Se concatenan las pruebas P1+P2+P3+P4 para tener una sola línea de
        # tiempo continua del mejor individuo (cada prueba parte de t=0,
        # así que se suma un offset acumulado para que no se sobrepongan).
        all_segs = (segs1 or []) + (segs2 or []) + (segs3 or []) + (segs4 or [])

        ax7 = fig.add_subplot(gs[3, 1])
        ax8 = fig.add_subplot(gs[4, 0])
        ax9 = fig.add_subplot(gs[4, 1])

        t_offset  = 0.0
        pose_drawn = False   # flag: indica si se pintó al menos un segmento
        for seg in all_segs:
            if not seg.t or len(seg.t) != len(seg.x_real):
                continue
            t_shifted = [t + t_offset for t in seg.t]
            # Solo el primer segmento lleva label para no duplicarlos en la leyenda
            lbl_ref  = "deseada"  if not pose_drawn else "_nolegend_"
            lbl_real = "obtenida" if not pose_drawn else "_nolegend_"
            ax7.plot(t_shifted, seg.x_ref,  "--", lw=1.3, alpha=0.8,
                     color="tab:orange", label=lbl_ref)
            ax7.plot(t_shifted, seg.x_real, "-",  lw=1.3,
                     color="tab:blue",   label=lbl_real)
            ax8.plot(t_shifted, seg.y_ref,  "--", lw=1.3, alpha=0.8,
                     color="tab:orange", label=lbl_ref)
            ax8.plot(t_shifted, seg.y_real, "-",  lw=1.3,
                     color="tab:blue",   label=lbl_real)
            ax9.plot(t_shifted, [math.degrees(v) for v in seg.yaw_ref],  "--",
                     lw=1.3, alpha=0.8, color="tab:orange", label=lbl_ref)
            ax9.plot(t_shifted, [math.degrees(v) for v in seg.yaw_real], "-",
                     lw=1.3, color="tab:blue", label=lbl_real)
            if seg.t:
                t_offset += seg.t[-1] + 0.1
            pose_drawn = True

        for ax, title, ylabel in [
            (ax7, "Pose X — deseada vs obtenida (P1→P2→P3→P4)", "x (m)"),
            (ax8, "Pose Y — deseada vs obtenida (P1→P2→P3→P4)", "y (m)"),
            (ax9, "Pose Yaw — deseada vs obtenida (P1→P2→P3→P4)", "yaw (°)"),
        ]:
            ax.set_title(title); ax.set_xlabel("t (s, concatenado)"); ax.set_ylabel(ylabel)
            ax.grid(True, alpha=0.3)
            if pose_drawn:
                ax.legend(fontsize=7)

        fig.savefig(OUT_PNG, dpi=150, bbox_inches="tight")
        plt.close(fig)
        print(f"[plot] PNG guardado en {os.path.abspath(OUT_PNG)}")
    except ImportError:
        print("[plot] matplotlib no disponible — omitiendo PNG")

    # ── HTML interactivo ─────────────────────────────────────────────────────
    try:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots

        fig = make_subplots(
            rows=5, cols=2,
            subplot_titles=[
                "Evolución del fitness", "Ganancias del mejor individuo",
                "P1 — vel X (ref vs real)", "P2 — vel angular (ref vs real)",
                "P3 — error de posición",  "Distribución Kp–Ki",
                "Pose X — deseada vs obtenida", "Pose Y — deseada vs obtenida",
                "Pose Yaw — deseada vs obtenida", "P4 — vel Y (ref vs real)",
            ],
            vertical_spacing=0.07, horizontal_spacing=0.10,
        )

        fig.add_trace(go.Scatter(x=gens, y=min_fit,  name="min",
                      mode="lines+markers", line=dict(color="green")),  row=1, col=1)
        fig.add_trace(go.Scatter(x=gens, y=mean_fit, name="media",
                      mode="lines+markers", line=dict(color="royalblue")), row=1, col=1)
        fig.add_trace(go.Scatter(x=gens, y=max_fit,  name="max",
                      mode="lines+markers", line=dict(color="red")),    row=1, col=1)

        fig.add_trace(go.Scatter(x=gens, y=best_kps, name="Kp",
                      mode="lines+markers", line=dict(color="red")),   row=1, col=2)
        fig.add_trace(go.Scatter(x=gens, y=best_kis, name="Ki",
                      mode="lines+markers", line=dict(color="green")), row=1, col=2)
        fig.add_trace(go.Scatter(x=gens, y=best_kds, name="Kd",
                      mode="lines+markers", line=dict(color="blue")),  row=1, col=2)
        for i, g in enumerate(gen_logs):           # CHANGELOG #10 — inicio de ronda
            if i > 0 and g.round != gen_logs[i - 1].round:
                for c in (1, 2):
                    fig.add_vline(x=g.gen - 0.5, line_dash="dash", line_color="gray",
                                  row=1, col=c)

        COLORS = ["#e41a1c","#377eb8","#4daf4a","#984ea3","#ff7f00"]
        for ci, seg in enumerate(segs1 or []):
            if not seg.t or len(seg.t) != len(seg.vx_real): continue
            c = COLORS[ci % len(COLORS)]
            fig.add_trace(go.Scatter(x=seg.t, y=seg.vx_ref,  name=f"{seg.name} ref",
                          line=dict(dash="dash", color=c)), row=2, col=1)
            fig.add_trace(go.Scatter(x=seg.t, y=seg.vx_real, name=f"{seg.name} encoders",
                          line=dict(color=c)), row=2, col=1)
            if _has_gt(seg, "vx_gt"):
                fig.add_trace(go.Scatter(x=seg.t, y=seg.vx_gt, name=f"{seg.name} ground truth",
                              line=dict(dash="dot", color=c)), row=2, col=1)

        for ci, seg in enumerate(segs2 or []):
            if not seg.t or len(seg.t) != len(seg.wz_real): continue
            c = COLORS[ci % len(COLORS)]
            fig.add_trace(go.Scatter(x=seg.t, y=seg.wz_ref,  name=f"{seg.name} ref",
                          line=dict(dash="dash", color=c)), row=2, col=2)
            fig.add_trace(go.Scatter(x=seg.t, y=seg.wz_real, name=f"{seg.name} real",
                          line=dict(color=c)), row=2, col=2)

        for ci, seg in enumerate(segs3 or []):
            if not seg.t or len(seg.t) != len(seg.pos_err): continue
            fig.add_trace(go.Scatter(x=seg.t, y=seg.pos_err, name=seg.name,
                          line=dict(color=COLORS[ci % len(COLORS)])), row=3, col=1)
        fig.add_hline(y=POS_TOL, line_dash="dot", line_color="red",
                      annotation_text=f"tol {POS_TOL}m", row=3, col=1)

        for ci, seg in enumerate(segs4 or []):
            if not seg.t or len(seg.t) != len(seg.vy_real): continue
            c = COLORS[ci % len(COLORS)]
            fig.add_trace(go.Scatter(x=seg.t, y=seg.vy_ref,  name=f"{seg.name} ref",
                          line=dict(dash="dash", color=c)), row=5, col=2)
            fig.add_trace(go.Scatter(x=seg.t, y=seg.vy_real, name=f"{seg.name} encoders",
                          line=dict(color=c)), row=5, col=2)
            if _has_gt(seg, "vy_gt"):
                fig.add_trace(go.Scatter(x=seg.t, y=seg.vy_gt, name=f"{seg.name} ground truth",
                              line=dict(dash="dot", color=c)), row=5, col=2)

        fig.add_trace(
            go.Scatter(x=all_kp, y=all_ki, mode="markers",
                       marker=dict(color=all_fit, colorscale="Viridis_r", size=8,
                                   showscale=True,
                                   colorbar=dict(title="Fitness", x=1.02)),
                       text=[f"ronda={i.round} gen={i.gen} fit={i.fitness:.4f}" for i in all_inds],
                       hoverinfo="text+x+y", name="individuos"),
            row=3, col=2)
        fig.add_trace(
            go.Scatter(x=[best_kp], y=[best_ki], mode="markers",
                       marker=dict(symbol="star", size=18, color="red"), name="mejor"),
            row=3, col=2)

        # ── Pose deseada vs obtenida — series de tiempo concatenadas ──────────
        all_segs = (segs1 or []) + (segs2 or []) + (segs3 or []) + (segs4 or [])
        t_offset = 0.0
        first_pose_trace = True
        for seg in all_segs:
            if not seg.t or len(seg.t) != len(seg.x_real):
                continue
            t_shifted = [t + t_offset for t in seg.t]
            show_leg  = first_pose_trace

            fig.add_trace(go.Scatter(
                x=t_shifted, y=seg.x_ref, name="deseada",
                legendgroup="pose_ref", showlegend=show_leg,
                line=dict(dash="dash", color="orange")), row=4, col=1)
            fig.add_trace(go.Scatter(
                x=t_shifted, y=seg.x_real, name="obtenida",
                legendgroup="pose_real", showlegend=show_leg,
                line=dict(color="royalblue")), row=4, col=1)

            fig.add_trace(go.Scatter(
                x=t_shifted, y=seg.y_ref, name="deseada",
                legendgroup="pose_ref", showlegend=False,
                line=dict(dash="dash", color="orange")), row=4, col=2)
            fig.add_trace(go.Scatter(
                x=t_shifted, y=seg.y_real, name="obtenida",
                legendgroup="pose_real", showlegend=False,
                line=dict(color="royalblue")), row=4, col=2)

            yaw_ref_deg  = [math.degrees(v) for v in seg.yaw_ref]
            yaw_real_deg = [math.degrees(v) for v in seg.yaw_real]
            fig.add_trace(go.Scatter(
                x=t_shifted, y=yaw_ref_deg, name="deseada",
                legendgroup="pose_ref", showlegend=False,
                line=dict(dash="dash", color="orange")), row=5, col=1)
            fig.add_trace(go.Scatter(
                x=t_shifted, y=yaw_real_deg, name="obtenida",
                legendgroup="pose_real", showlegend=False,
                line=dict(color="royalblue")), row=5, col=1)

            first_pose_trace = False
            if seg.t:
                t_offset += seg.t[-1] + 0.1

        fig.update_xaxes(title_text="t (s, concatenado P1→P2→P3→P4)", row=4, col=1)
        fig.update_xaxes(title_text="t (s, concatenado P1→P2→P3→P4)", row=5, col=1)
        fig.update_xaxes(title_text="t (s, concatenado P1→P2→P3→P4)", row=4, col=2)
        fig.update_yaxes(title_text="x (m)",   row=4, col=1)
        fig.update_yaxes(title_text="y (m)",   row=4, col=2)
        fig.update_yaxes(title_text="yaw (°)", row=5, col=1)

        fig.update_layout(
            height=1700, width=1300,
            title_text=(f"AG — Sintonización PID base mecanum<br>"
                        f"<sub>Mejor: Kp={best_kp:.4f} Ki={best_ki:.4f} Kd={best_kd:.4f}</sub>"),
            template="plotly_white",
        )

        html_path = os.path.abspath(OUT_HTML)
        fig.write_html(html_path)
        print(f"[plot] HTML guardado en {html_path}")
        webbrowser.open('file://' + html_path)

    except ImportError:
        print("[plot] plotly no disponible — omitiendo HTML")


# ══════════════════════════════════════════════════════════════════════════════
# Decorador de bounds para operadores genéticos
# ══════════════════════════════════════════════════════════════════════════════
def _bounded(func):
    def wrapper(*args, **kwargs):
        off = func(*args, **kwargs)
        for child in off:
            for i, (lo, hi) in enumerate([KP_RANGE, KI_RANGE, KD_RANGE]):
                child[i] = round(float(max(lo, min(hi, child[i]))), GAIN_DECIMALS)
        return off
    return wrapper


# ══════════════════════════════════════════════════════════════════════════════
# Callback de estadísticas por generación
# ══════════════════════════════════════════════════════════════════════════════
def _make_gen_callback(node: AGMotionEvaluator):
    def _cb(pop, gen, **kwargs):
        fits = [ind.fitness.values[0] for ind in pop]
        best = min(pop, key=lambda i: i.fitness.values[0])
        # gen global = generaciones de rondas previas + gen local (CHANGELOG #8)
        glog = GenLog(
            gen=node._gen_offset + gen,
            min_fit=min(fits), mean_fit=sum(fits)/len(fits), max_fit=max(fits),
            best_kp=best[0], best_ki=best[1], best_kd=best[2],
            round=node._current_round)
        node._gen_logs.append(glog)
        node._current_gen = gen + 1
        node._current_idx = 0
        node.get_logger().info(
            f"[RONDA {node._current_round} | GEN {gen}] min={glog.min_fit:.5f} "
            f"mean={glog.mean_fit:.5f} "
            f"best=[{best[0]:.3f},{best[1]:.3f},{best[2]:.3f}]")
    return _cb


# ══════════════════════════════════════════════════════════════════════════════
# CHANGELOG #7 / #8 — descarte por RTF y rondas con semilla
# ══════════════════════════════════════════════════════════════════════════════
def _random_individual(toolbox):
    ind = toolbox.individual()
    for i in range(3):
        ind[i] = round(ind[i], GAIN_DECIMALS)
    return ind


def _evaluate_slot(ind, toolbox, node: AGMotionEvaluator):
    """Evalúa `ind`. Si agota los intentos por RTF, lo reemplaza IN SITU por un
    controlador aleatorio nuevo y vuelve a evaluar. El contador de individuo
    (_current_idx) solo avanza en evaluaciones válidas, así que el descarte no
    consume un número de individuo."""
    consecutive = 0
    while True:
        try:
            ind.fitness.values = toolbox.evaluate(ind)
            return
        except RTFExhausted as e:
            consecutive += 1
            node._discarded.append({
                "round": node._current_round, "gen": node._current_gen,
                "slot": node._current_idx,
                "kp": ind[0], "ki": ind[1], "kd": ind[2], "reason": str(e)})
            node.get_logger().warn(
                f"[RTF] Controlador descartado (Kp={ind[0]:.3f} Ki={ind[1]:.3f} "
                f"Kd={ind[2]:.3f}) tras {RTF_MAX_RETRIES} intentos — "
                f"se pasa al siguiente controlador en el mismo hueco "
                f"(Ind {node._current_idx + 1}/{POP_SIZE}).")
            if consecutive >= MAX_CONSECUTIVE_DISCARDS:
                raise RuntimeError(
                    f"{consecutive} controladores consecutivos descartados por RTF "
                    f"< {RTF_MIN}: Gazebo está sobrecargado, abortando.")
            ind[:] = _random_individual(toolbox)


def _run_round(node, toolbox, gen_cb, seed, round_idx, check_gen1):
    """Una ronda completa del AG (población inicial con `seed` incluida).

    check_gen1=True: tras la 1a generación se exige una mejora >=
    MIN_IMPROVEMENT_GEN1 respecto al fitness de la semilla; si no se cumple la
    ronda se corta y devuelve stopped_early=True.

    Devuelve (mejor_individuo_de_la_ronda, stopped_early, generaciones_corridas).
    """
    node._current_round = round_idx
    node._current_gen   = 0
    node._current_idx   = 0
    hof = tools.HallOfFame(5)

    seed_r = [round(float(v), GAIN_DECIMALS) for v in seed]
    node.get_logger().info(
        f"########## RONDA {round_idx} — semilla Kp={seed_r[0]:.3f} "
        f"Ki={seed_r[1]:.3f} Kd={seed_r[2]:.3f} ##########")

    pop = toolbox.population(n=POP_SIZE)
    for ind in pop:
        for i in range(3):
            ind[i] = round(ind[i], GAIN_DECIMALS)
    pop[0][:] = seed_r                       # la semilla ocupa el individuo 1

    _evaluate_slot(pop[0], toolbox, node)    # se evalúa primero
    seed_fit = (pop[0].fitness.values[0]
                if [round(v, GAIN_DECIMALS) for v in pop[0]] == seed_r else None)
    for ind in pop[1:]:
        _evaluate_slot(ind, toolbox, node)
    hof.update(pop)

    if seed_fit is None:   # la semilla fue descartada por RTF: referencia alternativa
        seed_fit = min(ind.fitness.values[0] for ind in pop)
        node.get_logger().warn(
            "La semilla fue descartada por RTF; la referencia del 10 % será "
            "el mejor fitness de la población inicial.")
    node.get_logger().info(f"[RONDA {round_idx}] fitness de referencia (semilla) = {seed_fit:.5f}")

    stopped_early, improvement, gens_run = False, None, 0
    for gen in range(N_GEN):
        node._current_gen = gen + 1
        node._current_idx = 0

        offspring = algorithms.varAnd(pop, toolbox, CX_PROB, MUT_PROB)
        invalid_ind = [ind for ind in offspring if not ind.fitness.valid]
        for ind in invalid_ind:
            _evaluate_slot(ind, toolbox, node)

        # CHANGELOG #3 — elitismo
        n_elite = len(hof)
        elites  = [toolbox.clone(ind) for ind in hof]
        pop[:]  = toolbox.select(offspring, len(pop) - n_elite) + elites

        hof.update(pop)
        gen_cb(pop, gen)
        gens_run += 1

        if check_gen1 and gen == 0:
            best_fit = hof[0].fitness.values[0]
            improvement = (seed_fit - best_fit) / seed_fit if seed_fit > 0 else 0.0
            node.get_logger().info(
                f"[RONDA {round_idx}] mejora tras la 1a generación: "
                f"{improvement*100:.2f} % (mínimo exigido "
                f"{MIN_IMPROVEMENT_GEN1*100:.0f} %)")
            if improvement < MIN_IMPROVEMENT_GEN1:
                stopped_early = True
                break

    best = toolbox.clone(hof[0])
    node._round_logs.append({
        "round": round_idx, "seed": seed_r, "seed_fitness": seed_fit,
        "best": {"kp": best[0], "ki": best[1], "kd": best[2],
                 "fitness": best.fitness.values[0]},
        "improvement_gen1": improvement, "stopped_early": stopped_early,
        "generations_run": gens_run})
    return best, stopped_early, gens_run


# ══════════════════════════════════════════════════════════════════════════════
# main
# ══════════════════════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = AGMotionEvaluator()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    while node._now() == 0.0:
        time.sleep(0.05)
    node.get_logger().info("Reloj de simulación activo.")

    # CHANGELOG #11 — semilla, entorno y medición de recursos
    global SEED, CONFIGS_CSV, CONFIG_REPS
    if os.environ.get("AG_SEED"):
        SEED = int(os.environ["AG_SEED"])
    if os.environ.get("AG_CONFIGS"):
        CONFIGS_CSV = os.environ["AG_CONFIGS"]
    if os.environ.get("AG_REPS"):
        CONFIG_REPS = int(os.environ["AG_REPS"])
    if SEED is not None:
        random.seed(SEED)
    env = _environment(node)
    node.get_logger().info(
        f"Simulador: {env['simulador']} | modo: {MODO} | semilla: {SEED} | "
        f"ground truth: {GT_TOPIC}")
    t_wall0, t_sim0 = _wall_time.time(), node._now()
    _r, _c = resource.getrusage(resource.RUSAGE_SELF), resource.getrusage(resource.RUSAGE_CHILDREN)
    ru0 = (_r.ru_utime + _r.ru_stime, _c.ru_utime + _c.ru_stime)
    sampler = _ResourceSampler()

    try:
        if CONFIGS_CSV:
            _run_configs(node, t_wall0, t_sim0, ru0, sampler, env)
            return
        toolbox = base.Toolbox()
        toolbox.register("kp", random.uniform, *KP_RANGE)
        toolbox.register("ki", random.uniform, *KI_RANGE)
        toolbox.register("kd", random.uniform, *KD_RANGE)
        toolbox.register("individual", tools.initCycle, creator.Individual,
                         (toolbox.kp, toolbox.ki, toolbox.kd), n=1)
        toolbox.register("population", tools.initRepeat, list, toolbox.individual)
        # CHANGELOG #7 — durante la evolución, límite de intentos por RTF
        toolbox.register("evaluate", node.evaluate, max_attempts=RTF_MAX_RETRIES)
        toolbox.register("mate",     tools.cxBlend, alpha=0.5)
        # CHANGELOG #5 — sigma por parámetro en vez de un valor fijo único,
        # escalado aproximadamente al 7-8% del rango de cada gen (antes,
        # sigma=0.5 fijo hacía la exploración de Kp/Ki muy lenta y la de Kd
        # demasiado brusca, al ser rangos de magnitudes muy distintas).
        toolbox.register("mutate",   tools.mutGaussian, mu=0, sigma=MUT_SIGMA, indpb=0.3)
        toolbox.register("select",   tools.selTournament, tournsize=3)
        toolbox.decorate("mate",   _bounded)
        toolbox.decorate("mutate", _bounded)

        gen_cb = _make_gen_callback(node)
        node.get_logger().info(
            f"Iniciando AG — pop={POP_SIZE}  gen={N_GEN}  "
            f"semilla inicial={SEED_INICIAL}  RTF_MAX_RETRIES={RTF_MAX_RETRIES}")

        # ── CHANGELOG #8 — rondas con semilla ────────────────────────────────
        seed = list(SEED_INICIAL)
        global_best = None
        for rnd in range(1, MAX_ROUNDS + 1):
            best_r, stopped, gens_run = _run_round(
                node, toolbox, gen_cb, seed, rnd, check_gen1=(rnd > 1))
            node._gen_offset += gens_run

            if (global_best is None or
                    best_r.fitness.values[0] < global_best.fitness.values[0]):
                global_best = best_r

            node.get_logger().info(
                f"[RONDA {rnd}] terminada — mejor de la ronda "
                f"{best_r.fitness.values[0]:.5f} | mejor global "
                f"{global_best.fitness.values[0]:.5f} "
                f"[{global_best[0]:.3f},{global_best[1]:.3f},{global_best[2]:.3f}]")

            if stopped:
                node.get_logger().info(
                    "La 1a generación no mejoró lo suficiente: se conserva el "
                    "mejor controlador global y termina la prueba.")
                break
            seed = [global_best[0], global_best[1], global_best[2]]
        else:
            node.get_logger().warn(
                f"Se alcanzó MAX_ROUNDS={MAX_ROUNDS} sin corte por mejora < "
                f"{MIN_IMPROVEMENT_GEN1*100:.0f} %.")

        best = global_best
        best_kp, best_ki, best_kd = best[0], best[1], best[2]
        node.get_logger().info("=" * 54)
        node.get_logger().info("MEJOR INDIVIDUO:")
        node.get_logger().info(f"  Kp = {best_kp:.6f}")
        node.get_logger().info(f"  Ki = {best_ki:.6f}")
        node.get_logger().info(f"  Kd = {best_kd:.6f}")
        node.get_logger().info(f"  Fitness = {best.fitness.values[0]:.6f}")
        node.get_logger().info(f"  Controladores descartados por RTF: {len(node._discarded)}")
        node.get_logger().info("=" * 54)

        node.get_logger().info("Grabando corrida final del mejor individuo...")
        segs1, segs2, segs3, segs4 = node.record_best(best)
        recursos = _resources(node, t_wall0, t_sim0, ru0, sampler)   # CHANGELOG #11
        sampler.stop()
        if node._gt_msgs == 0:
            node.get_logger().warn(
                f"No llegó {GT_TOPIC}: las razones 'gt' quedan en null.")

        def _seg_to_dict(s: SegmentLog):
            return {"name": s.name, "t": s.t,
                    "vx_ref": s.vx_ref, "vy_ref": s.vy_ref, "wz_ref": s.wz_ref,
                    "vx_real": s.vx_real, "vy_real": s.vy_real, "wz_real": s.wz_real,
                    "pos_err": s.pos_err,
                    "x_ref": s.x_ref, "y_ref": s.y_ref, "yaw_ref": s.yaw_ref,
                    "x_real": s.x_real, "y_real": s.y_real, "yaw_real": s.yaw_real,
                    "vx_gt": s.vx_gt, "vy_gt": s.vy_gt, "wz_gt": s.wz_gt,
                    "x_gt": s.x_gt, "y_gt": s.y_gt, "yaw_gt": s.yaw_gt}

        results = {
            "entorno": env,                     # CHANGELOG #11
            "recursos": recursos,
            "config": {
                "pop_size": POP_SIZE, "n_gen": N_GEN,
                "dist_x": DIST_X, "dist_y": DIST_Y, "dist_return": DIST_RETURN,
                "rot_angle_deg": math.degrees(ROT_ANGLE),
                "vx_ref": VX_REF, "vy_ref": VY_REF, "wz_ref": WZ_REF,
                "weights": {"P1": W1, "P2": W2, "P3": W3, "P4": W4},
                "kp_range": KP_RANGE, "ki_range": KI_RANGE, "kd_range": KD_RANGE,
                "mut_sigma": MUT_SIGMA, "elitism": True,
                "seed_inicial": SEED_INICIAL,
                "min_improvement_gen1": MIN_IMPROVEMENT_GEN1,
                "max_rounds": MAX_ROUNDS,
                "rtf_min": RTF_MIN, "rtf_max_retries": RTF_MAX_RETRIES,
                "w_vel": W_VEL, "vel_rms_ref": VEL_RMS_REF, "wz_rms_ref": WZ_RMS_REF,
                "seed": SEED, "ctrl_dt": CTRL_DT, "pos_tol": POS_TOL, "yaw_tol": YAW_TOL,
                "cx_prob": CX_PROB, "mut_prob": MUT_PROB,
            },
            "best": {"kp": best_kp, "ki": best_ki, "kd": best_kd,
                     "fitness": best.fitness.values[0],
                     # CHANGELOG #11 — corrida grabada: costos y v_real/v_cmd
                     "record_costs": node._best_costs, "slip": node._best_slip},
            "individuals": [_individual_dict(i) for i in node._all_individuals],
            "rounds": node._round_logs,
            "discarded_rtf": node._discarded,
            "generations": [
                {"round": g.round, "gen": g.gen, "min": g.min_fit, "mean": g.mean_fit,
                 "max": g.max_fit, "best_kp": g.best_kp,
                 "best_ki": g.best_ki, "best_kd": g.best_kd}
                for g in node._gen_logs],
            "best_run": {
                "test1": [_seg_to_dict(s) for s in segs1],
                "test2": [_seg_to_dict(s) for s in segs2],
                "test3": [_seg_to_dict(s) for s in segs3],
                "test4": [_seg_to_dict(s) for s in segs4],
            },
        }

        json_path = os.path.abspath(OUT_JSON)
        with open(json_path, "w") as f:
            json.dump(results, f, indent=2)
        _log_resources(node, recursos)
        sl = node._best_slip
        if sl.get("P4", {}).get("vy", {}).get("gt") is not None:
            node.get_logger().info(
                f"v_y,real/v_y,cmd (P4, ground truth): {sl['P4']['vy']['gt']:.3f} | "
                f"con /odom: {sl['P4']['vy']['odom']:.3f}")
        node.get_logger().info(f"JSON guardado en {json_path}")

        _build_plots(node._gen_logs, node._all_individuals,
                     segs1, segs2, segs3, segs4,
                     best_kp, best_ki, best_kd)

    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()