import yaml
from PyQt5.QtWidgets import *

from ur5_panel import config_store


class UIControllerConfigMixin:
    """
    Config de controlador (pestaña 2). Por robot: modo (Teleoperation/
    Trayectoria), tipo de controlador (QP/Sliding/Impedancia), las 2
    matrices de mapeo de mapping_matrix.py, y los botones Start/Stop que
    llaman a panel.py:start_controller/stop_controller (esos arman el
    'ros2 run ur5_controller controller_node' con todo r{id}_control_config).
    El layout cambia dinamicamente segun el modo elegido: ver
    widget_controller_changed mas abajo.
    """

    def set_controller(self, robot_id):
        """Arma el tab 'Control' (modo, tipo, mapeos, botones Start/Stop)
        y 'Advanced' (las 2 matrices de mapeo) del robot indicado ("r1"/"r2").
        Al final llama cambiar_widget_controller (conecta el combo de modo a
        widget_controller_changed) y setup_control_config_connections
        (conecta todo lo demas a r{id}_control_config). El tipo de robot ("ur")
        no se guarda aca: panel.py:start_controller lo lee directo de
        r{id}_config["ur_type"] al armar el comando."""
        g = lambda name: getattr(self, f"{robot_id}_{name}") # self.r#_name
        s = lambda name, value: setattr(self, f"{robot_id}_{name}", value) # self.r#_name = value
        control_config = g("control_config")
        controller_widget = g("controller_widget")

        g("controller_layout").addTab(controller_widget, "Control")
        g("controller_layout").addTab(g("controller_adv_widget"), "Advanced")

        #inputs de Controller
        s("control_mode_input", QComboBox())
        g("control_mode_input").addItems(getattr(self, f"control_mode_{robot_id}"))
        s("trayectories", QComboBox()) # self.r#_trayectories = QComboBox()
        traj_labels = {
            1: "Curva Helicoidal",
            2: "Linea Recta",
            3: "Circunferencia",
            4: "Waypoint",
        }
        g("trayectories").addItems(list(traj_labels.values()))
        try:
            modo_traj_inicial = int(float(control_config.get("traj_mode", 1)))
        except (ValueError, TypeError):
            modo_traj_inicial = 1
        g("trayectories").setCurrentText(traj_labels.get(modo_traj_inicial, "Curva Helicoidal"))
        s("controles", QComboBox())
        g("controles").addItems(["Optimizador", "Sliding", "Impedancia"])
        g("controles").setCurrentText("Optimizador" if control_config["controller_type"] == "QP" else ("Sliding" if control_config["controller_type"] == "SLD" else "Impedancia"))
        s("q_target", QLineEdit()); g("q_target").setText(control_config["q_target"][1:-1])
        s("force_escala", QLineEdit()); g("force_escala").setText(str(control_config.get("force_escala", "0.0075")))
        g("force_escala").setToolTip("Escala fuerza -> háptico (parámetro force_escala del feedback_node)")
        s("frequency", QLineEdit()); g("frequency").setText(str(control_config.get("ctrl_hz", 100.0)))

        # Parámetros de trayectoria periódica/relativa (modos 1, 2, 3) vs Waypoint absoluto (modo 4)
        s("A", QLineEdit()); g("A").setText(str(control_config["traj_A"]).strip("[]")); g("A").setToolTip("Amplitud / desplazamiento de la trayectoria (x,y,z) en metros"); g("A").setFixedWidth(120)
        s("c0", QLineEdit()); g("c0").setText(str(control_config["traj_c0"])); g("c0").setToolTip("Constante de cambio"); g("c0").setFixedWidth(40)
        s("wn", QLineEdit()); g("wn").setText(str(control_config["traj_wn"])); g("wn").setToolTip("Velocidad angular"); g("wn").setFixedWidth(40)

        periodic_widget = QWidget()
        periodic_layout = QHBoxLayout(periodic_widget)
        periodic_layout.setContentsMargins(0, 0, 0, 0)
        periodic_layout.addWidget(QLabel("A:")); periodic_layout.addWidget(g("A"))
        periodic_layout.addWidget(QLabel("c0:")); periodic_layout.addWidget(g("c0"))
        periodic_layout.addWidget(QLabel("wn:")); periodic_layout.addWidget(g("wn"))
        periodic_layout.addStretch()

        s("waypoint", QLineEdit())
        g("waypoint").setText(str(control_config.get("traj_waypoint", "[0.0, 0.5, 0.4]")).strip("[]"))
        g("waypoint").setToolTip("Coordenada destino absoluta (x, y, z) en metros en el marco world")
        g("waypoint").setFixedWidth(135)
        s("traj_duration", QLineEdit())
        g("traj_duration").setText(str(control_config.get("traj_duration", "5.0")))
        g("traj_duration").setToolTip("Tiempo en segundos para llegar al waypoint")
        g("traj_duration").setFixedWidth(45)

        waypoint_widget = QWidget()
        waypoint_layout = QHBoxLayout(waypoint_widget)
        waypoint_layout.setContentsMargins(0, 0, 0, 0)
        waypoint_layout.addWidget(QLabel("WP (x,y,z):")); waypoint_layout.addWidget(g("waypoint"))
        waypoint_layout.addWidget(QLabel("T (s):")); waypoint_layout.addWidget(g("traj_duration"))
        waypoint_layout.addStretch()

        s("graf_stack", QStackedWidget())
        g("graf_stack").addWidget(periodic_widget)
        g("graf_stack").addWidget(waypoint_widget)
        g("graf_stack").setCurrentIndex(1 if modo_traj_inicial == 4 else 0)

        s("graf_layout", QHBoxLayout())
        g("graf_layout").setContentsMargins(0, 0, 0, 0)
        s("graf_widget", QWidget()); g("graf_widget").setLayout(g("graf_layout"))
        g("graf_layout").addWidget(g("graf_stack"))

        mode_layout = QGridLayout()
        adv_mode_layout = QGridLayout()

        s("checkbox_safe_trayectory", QCheckBox("Save Trajectory"))
        g("checkbox_safe_trayectory").setChecked(True)

        botones_layout = QHBoxLayout()
        botones_widget = QWidget(); botones_widget.setLayout(botones_layout)
        s("boton_start_controller", QPushButton("Start Controller"))
        s("boton_detener_controller", QPushButton("Stop Controller")); g("boton_detener_controller").setEnabled(False)
        boton_home = QPushButton("Home")

        g("boton_start_controller").clicked.connect(lambda: self.start_controller(robot_id))
        g("boton_detener_controller").clicked.connect(lambda: self.stop_controller(robot_id))
        boton_home.clicked.connect(lambda: self.home_controller(robot_id))

        botones_layout.addWidget(g("boton_start_controller"))
        botones_layout.addWidget(g("boton_detener_controller"))
        

        mode_layout.addWidget(QLabel("Control Mode:"), 0, 0);  mode_layout.addWidget(g("control_mode_input"), 0, 1)
        mode_layout.addWidget(g("checkbox_safe_trayectory"), 1, 0);     mode_layout.addWidget(g("controles"), 1, 1)
        if g("control_mode_input").currentText() == "Trayectoria":
            mode_layout.addWidget(g("trayectories"), 2, 1)
            mode_layout.addWidget(g("graf_widget"), 3, 0,1,2)
        else:
            mode_layout.addWidget(QLabel(""), 2, 0);        mode_layout.addWidget(QLabel(""), 2, 1) # Espaciadores para mantener el diseño
            mode_layout.addWidget(QLabel(""), 3, 0,1,2) # Espaciadores para mantener el diseño
        
        mode_layout.addWidget(boton_home, 4, 0);            mode_layout.addWidget(g("q_target"), 4, 1)

        mode_layout.addWidget(QLabel("Frecuencia:"), 5, 0); mode_layout.addWidget(g("frequency"), 5, 1)
        mode_layout.addWidget(QLabel("Escala de fuerza:"), 6, 0); mode_layout.addWidget(g("force_escala"), 6, 1)
        
        mode_layout.addWidget(botones_widget, 7, 0, 1, 2)

        for tipo, title, joy, robot, ejes in (
            ("linear", "Movimiento Lineal", ["Joy X", "Joy Y", "Joy Z"], ["Robot X", "Robot Y", "Robot Z"], ["x", "y", "z"]),
            ("rot", "Movimiento Rotacional", ["Joy RX", "Joy RY", "Joy RZ"], ["Robot RX", "Robot RY", "Robot RZ"], ["roll", "pitch", "yaw"]),
        ):
            key = f"{robot_id}_{tipo}"
            # Valores guardados (map_*/sign_*); si no son una permutacion valida, 0,1,2
            try:
                guardado = [int(float(control_config[f"map_{e}"])) for e in ejes]
            except (KeyError, ValueError, TypeError):
                guardado = []
            if sorted(guardado) != [0, 1, 2]:
                guardado = [0, 1, 2]
            s(f"{tipo}_widget", self._create_mapping_matrix(
                key=key,
                title=title,
                row_labels=joy,
                col_labels=robot,
                initial_selection=guardado,
                parent=controller_widget,
            ))
            # Mantener nombres antiguos por compatibilidad
            data = self._mapping_matrices[key]
            for check, e in zip(data["invert_checks"], ejes):
                try:
                    check.setChecked(float(control_config[f"sign_{e}"]) < 0)
                except (KeyError, ValueError, TypeError):
                    pass
            s(f"{tipo}_invert_checks", data["invert_checks"])
            s(f"{tipo}_map_groups", data["groups"])
            s(f"{tipo}_map_radios", data["radios"])
            s(f"{tipo}_seleccion_actual", data["selection"])

        adv_mode_layout.addWidget(g("linear_widget"), 5, 0, 1, 2)
        adv_mode_layout.addWidget(g("rot_widget"), 6, 0, 1, 2)

        controller_widget.setLayout(mode_layout)
        g("controller_adv_widget").setLayout(adv_mode_layout)

        self.cambiar_widget_controller(robot_id)
        self.setup_control_config_connections(robot_id)


    def setup_control_config_connections(self, robot_id):
        """Conecta los combos (modo/trayectoria/tipo de controlador) y las
        2 matrices de mapeo del robot indicado a update_control_config /
        on_linear_mapping_changed / on_rot_mapping_changed / on_*_invert_changed,
        que son quienes finalmente escriben en r{id}_control_config."""
        getattr(self, f"{robot_id}_control_mode_input").currentTextChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id, 'geomagic', "true" if text == "Teleoperation" else "false")
        )
        traj_mode_by_text = {
            "Curva Helicoidal": 1,
            "Linea Recta": 2,
            "Circunferencia": 3,
            "Waypoint": 4,
        }
        def _on_traj_changed(text, r_id=robot_id):
            modo = traj_mode_by_text.get(text, 1)
            self.update_control_config(r_id, 'traj_mode', modo)
            getattr(self, f"{r_id}_graf_stack").setCurrentIndex(1 if modo == 4 else 0)

        getattr(self, f"{robot_id}_trayectories").currentTextChanged.connect(_on_traj_changed)
        getattr(self,f"{robot_id}_controles").currentTextChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'controller_type', "QP" if text=="Optimizador" else ("SLD" if text == "Sliding" else "IMP"))
        )
        getattr(self,f"{robot_id}_q_target").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'q_target', f"[{text}]")
        )
        getattr(self,f"{robot_id}_A").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'traj_A', f"[{text}]")
        )
        getattr(self,f"{robot_id}_c0").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'traj_c0', float(text) if text else None)
        )
        getattr(self,f"{robot_id}_wn").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'traj_wn', float(text) if text else None)
        )
        getattr(self,f"{robot_id}_waypoint").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'traj_waypoint', f"[{text}]")
        )
        getattr(self,f"{robot_id}_traj_duration").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'traj_duration', text.strip() if text.strip() else "5.0")
        )
        getattr(self,f"{robot_id}_frequency").textChanged.connect(
            lambda text, r_id=robot_id: self.update_control_config(r_id,'ctrl_hz', float(text) if text else 100.0)
        )

        def _on_force_escala(text, r_id=robot_id):
            try:
                val = float(text)
            except ValueError:
                return  # ignora texto incompleto/invalido mientras se escribe
            if val < 0.0:
                return
            self.update_control_config(r_id, 'force_escala', text.strip())
            if hasattr(self, 'monitor'):
                self.monitor.set_force_escala(r_id, val)
        getattr(self,f"{robot_id}_force_escala").textChanged.connect(_on_force_escala)

        linear_data = self._mapping_matrices.get(f"{robot_id}_linear")
        if linear_data:
            for i, checkbox in enumerate(linear_data["invert_checks"]):
                checkbox.stateChanged.connect(
                    lambda state, r_id=robot_id, idx=i: self.on_linear_invert_changed(r_id, idx, state)
                )

            for i, radio in enumerate(linear_data["radios"]):
                for j, rb in enumerate(radio):
                    rb.clicked.connect(
                        lambda checked, r_id=robot_id, row=i, col=j: self.on_linear_mapping_changed(r_id, row, col)
                    )

        # Conectar señales de mapeo rotacional
        rot_data = self._mapping_matrices.get(f"{robot_id}_rot")
        if rot_data:
            for i, checkbox in enumerate(rot_data["invert_checks"]):
                checkbox.stateChanged.connect(
                    lambda state, r_id=robot_id, idx=i: self.on_rot_invert_changed(r_id, idx, state)
            )
            for i, radio in enumerate(rot_data["radios"]):
                for j, rb in enumerate(radio):
                    rb.clicked.connect(
                        lambda checked, r_id=robot_id, row=i, col=j: self.on_rot_mapping_changed(r_id, row, col)
                    )



    def update_control_config(self, robot_id, key, value):
        """Escribe una clave en r{id}_control_config y persiste a disco.
        r{id}_control_config ES r{id}_config["controller"] (mismo objeto,
        ver initialize_config_variables en ui_menu.py), asi que escribir aca
        ya modifica r{id}_config; solo falta volcarlo a
        ~/.ros/ur5_panel/config.json, igual que hace update_config()."""
        config = getattr(self, f"{robot_id}_control_config")
        if key in config:
            config[key] = value
            print(f"{robot_id.upper()} Control Config updated: {key} = {value}") # Opcional: para depuración
            config_store.save_config({"r1": self.r1_config, "r2": self.r2_config})
        pass

    def on_linear_mapping_changed(self, robot_id, row_idx, col_idx):
        """Tras un click en la matriz lineal (ya resuelto por _on_mapping_clicked),
        vuelca la seleccion completa [Joy X/Y/Z -> Robot X/Y/Z] a
        map_x/map_y/map_z en r{id}_control_config."""
        config = getattr(self, f"{robot_id}_control_config")
        linear_data = self._mapping_matrices.get(f"{robot_id}_linear")
        if linear_data:
            lista = ["x","y","z"]
            # Actualizar todos los mapeos
            for i, col in enumerate(linear_data["selection"]):
                config[f"map_{lista[i]}"] = str(col)
            config_store.save_config({"r1": self.r1_config, "r2": self.r2_config})
            print(f"Linear mapping updated for {robot_id}: map_x={linear_data['selection'][0]}, map_y={linear_data['selection'][1]}, map_z={linear_data['selection'][2]}")

    def on_rot_mapping_changed(self, robot_id, row_idx, col_idx):
        """Igual que on_linear_mapping_changed pero para la matriz rotacional
        (Joy RX/RY/RZ -> Robot RX/RY/RZ), escribe map_roll/map_pitch/map_yaw."""
        config = getattr(self, f"{robot_id}_control_config")
        rot_data = self._mapping_matrices.get(f"{robot_id}_rot")
        if rot_data:
            lista = ["roll", "pitch", "yaw"]
            # Actualizar todos los mapeos
            for i, col in enumerate(rot_data["selection"]):
                config[f"map_{lista[i]}"] = str(col)
            config_store.save_config({"r1": self.r1_config, "r2": self.r2_config})
            print(f"Rotational mapping updated for {robot_id}: map_roll={rot_data['selection'][0]}, map_pitch={rot_data['selection'][1]}, map_yaw={rot_data['selection'][2]}")

    def on_linear_invert_changed(self, robot_id, idx, state):
        """Checkbox de invertir signo (columna '-1' de la matriz lineal):
        recalcula sign_x/sign_y/sign_z (+1.0 o -1.0) en r{id}_control_config."""
        linear_data = self._mapping_matrices.get(f"{robot_id}_linear")
        if linear_data:
            keys = ["sign_x", "sign_y", "sign_z"]
            # Actualizar todos los signos
            for i, checkbox in enumerate(linear_data["invert_checks"]):
                sign = -1.0 if checkbox.isChecked() else 1.0
                self.update_control_config(robot_id, keys[i], str(sign))
            print(f"Linear signs updated for {robot_id}: x={getattr(self, f'{robot_id}_control_config')['sign_x']}, y={getattr(self, f'{robot_id}_control_config')['sign_y']}, z={getattr(self, f'{robot_id}_control_config')['sign_z']}")

    def on_rot_invert_changed(self, robot_id, idx, state):
        """Igual que on_linear_invert_changed pero para sign_roll/sign_pitch/sign_yaw."""
        rot_data = self._mapping_matrices.get(f"{robot_id}_rot")
        if rot_data:
            keys = ["sign_roll", "sign_pitch", "sign_yaw"]
            # Actualizar todos los signos
            for i, checkbox in enumerate(rot_data["invert_checks"]):
                sign = -1.0 if checkbox.isChecked() else 1.0
                self.update_control_config(robot_id, keys[i], str(sign))
            print(f"Rotational signs updated for {robot_id}: roll={getattr(self, f'{robot_id}_control_config')['sign_roll']}, pitch={getattr(self, f'{robot_id}_control_config')['sign_pitch']}, yaw={getattr(self, f'{robot_id}_control_config')['sign_yaw']}")



    def cambiar_widget_controller(self, robot_id):
        """Solo conecta el combo de modo a widget_controller_changed; el
        trabajo real de reacomodar widgets esta ahi."""
        getattr(self, f"{robot_id}_control_mode_input").currentTextChanged.connect(
            lambda text, r_id=robot_id: self.widget_controller_changed(r_id, text) #text = Teleoperation o Trayectoria
        )

    def widget_controller_changed(self, robot_id, new_mode):
        """Cuando cambia el modo (Teleoperation/Trayectoria), quita lo que
        haya en las filas 2-3 del grid del controlador y pone lo que
        corresponde al nuevo modo: en Teleoperation, espaciadores vacios; en
        Trayectoria, el combo de tipo de trayectoria + el campo Q Target.
        Depende de que set_controller haya puesto algo
        en esas posiciones exactas del grid (2,1)/(3,0)/(3,1) al construirlo."""
        if new_mode == self.control_mode_r1[0]: #new_mode = "Teleoperation"
            getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(2, 1).widget().setParent(None) # Elimina el widget actual en esa posición
            getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(3, 0).widget().setParent(None) # Elimina el widget de "Save Trajectory"
            #getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(3, 1).widget().setParent(None) # Elimina el widget de botones
            getattr(self, f"{robot_id}_controller_widget").layout().addWidget(QLabel(""), 2, 0) # Espaciador para mantener el diseño
            getattr(self, f"{robot_id}_controller_widget").layout().addWidget(QLabel(""), 2, 1) # Espaciador para mantener el diseño
            getattr(self, f"{robot_id}_controller_widget").layout().addWidget(QLabel(""), 3, 0 ,1 , 2) # Espaciador para mantener el diseño
            # getattr(self, f"{robot_id}_controller_widget").layout().addWidget(QLabel(""), 3, 1) # Espaciador para mantener el diseño

        elif new_mode == self.control_mode_r1[1]:
            getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(2, 1).widget().setParent(None) # Elimina el widget actual en esa posición
            getattr(self, f"{robot_id}_controller_widget").layout().addWidget(getattr(self, f"{robot_id}_trayectories"), 2, 1)
            getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(3, 0).widget().setParent(None) # Elimina el widget de "Save Trajectory"
            # getattr(self, f"{robot_id}_controller_widget").layout().itemAtPosition(3, 1).widget().setParent(None) # Elimina el widget de botones
            getattr(self, f"{robot_id}_controller_widget").layout().addWidget(getattr(self, f"{robot_id}_graf_widget"), 3, 0, 1, 2) # Espaciador para mantener el diseño
            # getattr(self, f"{robot_id}_controller_widget").layout().addWidget(getattr(self, f"{robot_id}_q_target"), 3, 1)

    def set_controller_menu(self):
        """Punto de entrada de la sección: arma set_controller
        para r1 y r2 y los cuelga en la pestaña 2 (llamado desde
        setup_ui, después de setup_menu())."""
        self.robots_controller_layout.addWidget(self.r1_controller_layout)
        self.robots_controller_layout.addWidget(self.r2_controller_layout)
        self.set_controller("r1")
        self.set_controller("r2")

    def home_controller(self, robot_id, on_done=None):
        """Lleva el robot a q_target (campo junto al boton Home) y al
        terminar deja forward_position_controller activo
        (RobotMonitor.ir_a_home, no bloquea). on_done(ok, mensaje) es
        opcional; siempre se imprime el resultado."""
        texto = getattr(self, f"{robot_id}_control_config")["q_target"]
        try:
            q_target = [float(q) for q in yaml.safe_load(texto)]
        except Exception as e:
            print(f"[{robot_id}] q_target inválido '{texto}': {e}")
            if on_done is not None:
                on_done(False, f"q_target inválido: {texto}")
            return

        def terminado(ok, mensaje):
            print(f"[{robot_id}] Home: {'OK' if ok else 'FALLO'} - {mensaje}")
            if on_done is not None:
                on_done(ok, mensaje)
        print(f"[{robot_id}] Enviando a home...")
        self.monitor.ir_a_home(robot_id, q_target, terminado)
