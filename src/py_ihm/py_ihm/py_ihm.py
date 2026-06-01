#! /usr/bin/python3
#colcon build --packages-select py_ihm - . install/setup.bash - ros2 run py_ihm ihm_ros2
import rclpy
from rclpy.node import Node

from std_msgs.msg import String

import sys
from PyQt5 import QtCore
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel,
    QPushButton, QVBoxLayout, QHBoxLayout, QFrame, QSizePolicy
)

from sensor_msgs.msg import Image as RosImage
from cv_bridge import CvBridge
import cv2
from PyQt5.QtGui import QImage, QPixmap
import numpy as np

from geometry_msgs.msg import Twist

########################################################################
# ── PALETA (mesma do projeto Tkinter) ───────────────────────────────
STYLE_ROOT = "background-color: #1a1d27;"

STYLE_TOPBAR = """
    QWidget#topbar {
        background-color: #0f1117;
        border-radius: 8px;
        padding: 4px;
    }
"""

STYLE_TITULO = "font-size: 15px; font-weight: bold; color: #e8eaf0; font-family: Courier;"

# Botão inativo
STYLE_BTN_INATIVO = """
    QPushButton {
        background-color: #242837;
        color: #8b90a7;
        border: 1px solid #2e3347;
        border-radius: 6px;
        padding: 8px 18px;
        font-size: 12px;
        font-weight: bold;
        font-family: Courier;
    }
    QPushButton:hover {
        background-color: #2e3347;
        color: #e8eaf0;
        border: 1px solid #6c63ff;
    }
"""

# Botão ativo — roxo de destaque, sem pseudo-estado :hover para não quebrar
STYLE_BTN_ATIVO = """
    QPushButton {
        background-color: #6c63ff;
        color: #ffffff;
        border: 1px solid #8b83ff;
        border-radius: 6px;
        padding: 8px 18px;
        font-size: 12px;
        font-weight: bold;
        font-family: Courier;
    }
"""

STYLE_VIDEO_LABEL = """
    QLabel {
        background-color: #0f1117;
        color: #555c78;
        border: 1px solid #2e3347;
        border-radius: 8px;
        font-size: 12px;
        font-family: Courier;
    }
"""

STYLE_TELE_CARD = """
    QFrame {
        background-color: #242837;
        border: 1px solid #2e3347;
        border-radius: 8px;
    }
"""

STYLE_TELE_LABEL = "font-size: 10px; color: #555c78; font-weight: bold; font-family: Courier;"
STYLE_TELE_VALUE = "font-size: 22px; font-weight: bold; color: #e8eaf0; font-family: Courier;"
STYLE_TELE_VALUE_ALERT = "font-size: 22px; font-weight: bold; color: #ff6b8a; font-family: Courier;"
STYLE_TELE_VALUE_OK    = "font-size: 14px; font-weight: bold; color: #3ddc97; padding-top: 4px; font-family: Courier;"

# Linha decorativa roxa (usada como separador)
STYLE_DIVIDER = "background-color: #6c63ff; max-height: 2px; border-radius: 1px;"

########################################################################

class MainWindow(QMainWindow):

    def __init__(self, parent=None):
        super(MainWindow, self).__init__(parent)

        self.setMinimumSize(740, 520)
        self.setWindowTitle("Tableau de Bord — Robot Mobile")
        self.setStyleSheet(STYLE_ROOT)

        # ── Widget central ──────────────────────────────────────────
        widget = QWidget()
        self.setCentralWidget(widget)
        root_layout = QVBoxLayout(widget)
        root_layout.setContentsMargins(14, 14, 14, 14)
        root_layout.setSpacing(10)

        # ── ZONA 1 : Topbar ──────────────────────────────────────────
        topbar = QWidget()
        topbar.setObjectName("topbar")
        topbar.setStyleSheet(STYLE_TOPBAR)
        topbar_layout = QHBoxLayout(topbar)
        topbar_layout.setContentsMargins(12, 8, 12, 8)
        topbar_layout.setSpacing(8)

        lbl_titulo = QLabel("◈  Tableau de Bord")
        lbl_titulo.setStyleSheet(STYLE_TITULO)
        topbar_layout.addWidget(lbl_titulo)
        topbar_layout.addStretch()

        self.btn_manuel    = QPushButton("Mode Manuel")
        self.btn_aleatoire = QPushButton("Mode Aléatoire")
        self.btn_tracking  = QPushButton("Mode Tracking")

        for btn in (self.btn_manuel, self.btn_aleatoire, self.btn_tracking):
            btn.setStyleSheet(STYLE_BTN_INATIVO)
            topbar_layout.addWidget(btn)

        # Botão ativo inicial — SEM chamar _set_btn_ativo antes de conectar signals
        self._btn_ativo = None
        self._set_btn_ativo(self.btn_manuel)

        # Conecta cada botão ao handler correto (que faz AMBAS as coisas)
        self.btn_manuel.clicked.connect(self.activer_mode_manuel)
        self.btn_aleatoire.clicked.connect(self.activer_mode_aleatoire)
        self.btn_tracking.clicked.connect(self.activer_mode_tracking)

        root_layout.addWidget(topbar)

        # Linha decorativa roxa abaixo da topbar
        divider = QLabel()
        divider.setStyleSheet(STYLE_DIVIDER)
        divider.setFixedHeight(2)
        root_layout.addWidget(divider)

        # ── ZONA 2 : Vídeos ──────────────────────────────────────────
        videos_layout = QHBoxLayout()
        videos_layout.setSpacing(10)

        self.lbl_video_brut    = self._make_video_widget("Flux Brut\n/camera/image_raw")
        self.lbl_video_traitee = self._make_video_widget("Flux Traité\n/camera/image_processed")

        videos_layout.addWidget(self.lbl_video_brut)
        videos_layout.addWidget(self.lbl_video_traitee)
        root_layout.addLayout(videos_layout)

        # ── ZONA 3 : Telemetria ───────────────────────────────────────
        tele_layout = QHBoxLayout()
        tele_layout.setSpacing(8)

        self.lbl_vitesse_lin,  c1 = self._make_tele_card("Vitesse linéaire", "0.00 m/s")
        self.lbl_vitesse_kmh,  c2 = self._make_tele_card("Vitesse linéaire", "0.00 km/h")
        self.lbl_vitesse_roues,c3 = self._make_tele_card("Vitesse roues",    "0 tr/min")
        self.lbl_obstacle,     c4 = self._make_tele_card("Obstacles",        "Aucun")
        self.lbl_obstacle.setStyleSheet(STYLE_TELE_VALUE_OK)

        for card in (c1, c2, c3, c4):
            tele_layout.addWidget(card)

        root_layout.addLayout(tele_layout)

        # ── ROS2 ─────────────────────────────────────────────────────
        rclpy.init(args=None)
        self.node = Node('py_ihm_node')
        self.pub_mode = self.node.create_publisher(String, 'cmd_mode', 10)
        self.i = 0

        self.pub_vel = self.node.create_publisher(Twist, '/cmd_vel', 10)
        
        self.mode_actuel = "MANUEL" # Vamos definir como padrão no início

        self.subscription = self.node.create_subscription(
            String, 'pyqt_topic_rec', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning

        self.bridge = CvBridge()

        self.sub_video_brut = self.node.create_subscription(
            RosImage, '/camera/image_raw', self.callback_video_brut, 10)

        self.sub_video_traitee = self.node.create_subscription(
            RosImage, '/camera/image_processed', self.callback_video_traitee, 10)

        self.timer = QTimer()
        self.timer.timeout.connect(self.onTimerTick)
        self.timer.start(5)

    # ── Helpers de UI ────────────────────────────────────────────────

    def _make_video_widget(self, titulo: str) -> QLabel:
        lbl = QLabel(self)
        lbl.setStyleSheet(STYLE_VIDEO_LABEL)
        lbl.setMinimumSize(320, 240)
        lbl.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setText(titulo)
        return lbl

    def _make_tele_card(self, titulo: str, valor_inicial: str):
        card = QFrame()
        card.setStyleSheet(STYLE_TELE_CARD)
        card.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(4)

        lbl_titulo = QLabel(titulo.upper())
        lbl_titulo.setStyleSheet(STYLE_TELE_LABEL)

        lbl_valor = QLabel(valor_inicial)
        lbl_valor.setStyleSheet(STYLE_TELE_VALUE)

        layout.addWidget(lbl_titulo)
        layout.addWidget(lbl_valor)

        return lbl_valor, card

    def _set_btn_ativo(self, btn: QPushButton):
        """Troca o estilo do botão anterior para inativo e marca o novo como ativo."""
        if self._btn_ativo and self._btn_ativo is not btn:
            self._btn_ativo.setStyleSheet(STYLE_BTN_INATIVO)
        btn.setStyleSheet(STYLE_BTN_ATIVO)
        self._btn_ativo = btn

    # ── Handlers de modo ─────────────────────────────────────────────
    # CORREÇÃO: cada handler chama _set_btn_ativo E envoyer_commande_mode

    def activer_mode_manuel(self):
        self.mode_actuel = "MANUEL"
        self._set_btn_ativo(self.btn_manuel)
        self.envoyer_commande_mode('MANUEL')

    def activer_mode_aleatoire(self):
        self.mode_actuel = "ALEATOIRE"
        self._set_btn_ativo(self.btn_aleatoire)
        self.envoyer_commande_mode('ALEATOIRE')

    def activer_mode_tracking(self):
        self.mode_actuel = "TRACKING"
        self._set_btn_ativo(self.btn_tracking)
        self.envoyer_commande_mode('TRACKING')

    def envoyer_commande_mode(self, mode: str):
        msg = String()
        msg.data = mode
        self.pub_mode.publish(msg)
        print(f"Mode envoyé au robot : {mode}")

    # ── Callbacks ROS2 ───────────────────────────────────────────────

    def listener_callback(self, msg):
        print(f'Données reçues: "{msg.data}"')
        try:
            vitesse_ms  = float(msg.data)
            vitesse_kmh = vitesse_ms * 3.6
            self.lbl_vitesse_lin.setText(f'{vitesse_ms:.2f} m/s')
            self.lbl_vitesse_lin.setStyleSheet(STYLE_TELE_VALUE)
            self.lbl_vitesse_kmh.setText(f'{vitesse_kmh:.2f} km/h')
            self.lbl_vitesse_kmh.setStyleSheet(STYLE_TELE_VALUE)
        except ValueError:
            print("Erreur : la donnée reçue n'est pas un nombre valide.")

    def convert_cv_qt(self, cv_img):
        rgb_image = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb_image.shape
        bytes_per_line = ch * w
        convert_to_Qt_format = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)
        p = convert_to_Qt_format.scaled(320, 240, QtCore.Qt.KeepAspectRatio)
        return QPixmap.fromImage(p)

    def callback_video_brut(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.lbl_video_brut.setPixmap(self.convert_cv_qt(cv_img))
        except Exception as e:
            print(f"Erreur conversion vidéo brut: {e}")

    def callback_video_traitee(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.lbl_video_traitee.setPixmap(self.convert_cv_qt(cv_img))
        except Exception as e:
            print(f"Erreur conversion vidéo traitée: {e}")

    # --- INÍCIO: Lógica de Controle pelo Teclado (Teleoperação) ---
    def keyPressEvent(self, event):
        """Dispara quando uma tecla é pressionada"""
        # Ignora a repetição automática da tecla se você a mantiver pressionada
        if event.isAutoRepeat():
            return
            
        # Só permite enviar velocidade se estiver no modo manual
        if self.mode_actuel != "MANUEL":
            return

        msg = Twist()
        
        # Mapeamento de teclas (W/A/S/D ou Setas)
        if event.key() in [QtCore.Qt.Key_Up, QtCore.Qt.Key_W]:
            msg.linear.x = 0.5  # Vai para frente (0.5 m/s)
        elif event.key() in [QtCore.Qt.Key_Down, QtCore.Qt.Key_S]:
            msg.linear.x = -0.5 # Dá ré
        elif event.key() in [QtCore.Qt.Key_Left, QtCore.Qt.Key_A]:
            msg.angular.z = 1.0 # Gira para a esquerda (1.0 rad/s)
        elif event.key() in [QtCore.Qt.Key_Right, QtCore.Qt.Key_D]:
            msg.angular.z = -1.0 # Gira para a direita
        else:
            return # Se apertar qualquer outra tecla, não faz nada

        self.pub_vel.publish(msg)
        print("Mouvement : Démarré")

    def keyReleaseEvent(self, event):
        """Dispara quando uma tecla é solta (Freio de segurança)"""
        if event.isAutoRepeat() or self.mode_actuel != "MANUEL":
            return

        # Se soltar qualquer uma das teclas de movimento, envia velocidade ZERO para frear
        teclas_controle = [
            QtCore.Qt.Key_Up, QtCore.Qt.Key_Down, QtCore.Qt.Key_Left, QtCore.Qt.Key_Right,
            QtCore.Qt.Key_W, QtCore.Qt.Key_A, QtCore.Qt.Key_S, QtCore.Qt.Key_D
        ]
        
        if event.key() in teclas_controle:
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.pub_vel.publish(msg)
            print("Mouvement : Arrêté (Frein)")
    # --- FIM: Lógica de Controle pelo Teclado ---

    def onTimerTick(self):
        rclpy.spin_once(self.node, executor=None, timeout_sec=0.01)

########################################################################

def main(args=None):
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())

if __name__ == '__main__':
    main()