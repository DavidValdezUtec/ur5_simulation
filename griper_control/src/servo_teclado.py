#!/usr/bin/env python3
import os
import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

ANGULO_INICIAL = 0.0   # posicion que se manda al arrancar
ANGULO_MIN = 0.0
ANGULO_MAX = 90.0
PASO = 10.0
TOPIC = 'servo_cmd'


class ServoTeclado(Node):
    def __init__(self):
        super().__init__('servo_teclado')
        self.declare_parameter('servo', 1)
        namespace = self.get_parameter('servo').get_parameter_value().integer_value
        topic = "servo" + str(namespace) + "/" + TOPIC
        print(f'Publicando en {topic}')
        self.pub = self.create_publisher(Float32, topic, 10)
        self.angulo = ANGULO_INICIAL
        self.create_timer(0.2, self.publicar)   # reenvia 5 veces por segundo

    def publicar(self):
        msg = Float32()
        msg.data = float(self.angulo)
        self.pub.publish(msg)

    def subir(self):
        self.angulo = min(ANGULO_MAX, self.angulo + PASO)

    def bajar(self):
        self.angulo = max(ANGULO_MIN, self.angulo - PASO)

    def subir_todo(self):
        self.angulo = ANGULO_MAX

    def bajar_todo(self):
        self.angulo = ANGULO_MIN


def main():
    if not sys.stdin.isatty():
        print('Este nodo necesita correr en una terminal interactiva.')
        return

    rclpy.init()
    nodo = ServoTeclado()

    fd = sys.stdin.fileno()
    config_original = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    print(f'Angulo inicial: {nodo.angulo:.0f}')
    print('Flecha arriba: +10   Flecha abajo: -10   q: salir')
    print('Flecha derecha: 90   Flecha izquierda: 0   q: salir')

    try:
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.05)

            if select.select([sys.stdin], [], [], 0)[0]:
                datos = os.read(fd, 8).decode(errors='ignore')
                anterior = nodo.angulo

                if '\x1b[A' in datos:
                    nodo.subir()
                elif '\x1b[B' in datos:
                    nodo.bajar()
                elif '\x1b[C' in datos:
                    nodo.subir_todo()
                elif '\x1b[D' in datos:
                    nodo.bajar_todo()
                elif 'q' in datos:
                    break

                if nodo.angulo != anterior:
                    print(f'Angulo: {nodo.angulo:.0f}')
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, config_original)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
