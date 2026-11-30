#!/usr/bin/python3

import hal, time, serial, traceback

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0)
time.sleep(2)  # el UNO se reinicia al abrir el puerto
ser.reset_input_buffer()

h = hal.component("movimiento_xz_accelstepper")

# --- salidas ---
for nombre in ("power_on", "power_off",            # -> halui.machine.on/off
               "estop_activate", "estop_reset",    # -> halui.estop.activate/reset
               "mode_auto", "prog_run",            # -> halui.mode.auto / program.run
               "x_home_sw", "z_home_sw",           # -> joint.N.home-sw-in
               "held", "estop_btn", "run_btn",     # estado de botones (observar)
               "habilitado"):                      # motores siguiendo la simulacion
    h.newpin(nombre, hal.HAL_BIT, hal.HAL_OUT)
h.newpin("x_pasos", hal.HAL_S32, hal.HAL_OUT)      # objetivo en pasos (observar)
h.newpin("z_pasos", hal.HAL_S32, hal.HAL_OUT)

# --- entradas ---
for nombre in ("is_on",            # <- halui.machine.is-on
               "estop_is_active",  # <- halui.estop.is-activated
               "is_auto"):         # <- halui.mode.is-auto
    h.newpin(nombre, hal.HAL_BIT, hal.HAL_IN)

h.ready()

# --- ESCALA: pasos por unidad de la simulacion (mm) ---
# 200 pasos/vuelta x microstepping 1/16 = 3200 pasos/vuelta
# 10 mm por vuelta -> 320 pasos/mm
PASOS_POR_MM_X = 20.0
PASOS_POR_MM_Z = 20.0
SALTO_MM = 2.032       # cambio mayor entre lecturas = se resincroniza sin mover

PULSO = 0.2          # duracion de los pulsos hacia halui (s)
ESPERA = 0.6         # tiempo minimo entre ordenes repetidas (s)
CADUCIDAD = 0.5      # sin mensajes del Arduino en este tiempo = comunicacion perdida

pulsos = {}                       # pin -> instante en que termina el pulso
t_cmd = {'power': 0, 'estop': 0}

t_msg = 0
boton = e_boton = r_boton = False
r_prev = None
run_estado = 0                    # 0 libre, 1 pedido, 2 esperando modo auto
t_run = 0
buf = b''

prev_x = prev_z = None
hab_prev = False

def pulso(nombre, ahora):
    h[nombre] = True
    pulsos[nombre] = ahora + PULSO

try:
    while True:
        time.sleep(0.02)
        ahora = time.time()

        # --- leer mensajes del Arduino ---
        buf += ser.read(64)
        while b'\n' in buf:
            linea, buf = buf.split(b'\n', 1)
            linea = linea.strip()
            if linea in (b'H0', b'H1'):
                boton = (linea == b'H1');   t_msg = ahora
            elif linea in (b'E0', b'E1'):
                e_boton = (linea == b'E1'); t_msg = ahora
            elif linea in (b'R0', b'R1'):
                r_boton = (linea == b'R1'); t_msg = ahora
            elif linea.startswith(b'L'):
                try:
                    v = int(linea[1:])
                    h['x_home_sw'] = bool(v // 10)
                    h['z_home_sw'] = bool(v % 10)
                    t_msg = ahora
                except ValueError:
                    pass

        fresco = (ahora - t_msg) < CADUCIDAD
        mantenido = boton and fresco                 # habilitar
        estop_pedido = e_boton or not fresco         # sin comunicacion = E-stop
        h['held'] = mantenido
        h['estop_btn'] = e_boton
        h['run_btn'] = r_boton

        # --- terminar pulsos vencidos ---
        for n in [n for n, t in pulsos.items() if ahora >= t]:
            h[n] = False
            del pulsos[n]

        # --- habilitar: la maquina sigue al boton ---
        if ('power_on' not in pulsos and 'power_off' not in pulsos
                and ahora - t_cmd['power'] > ESPERA):
            if mantenido and not h['is_on']:
                pulso('power_on', ahora);  t_cmd['power'] = ahora
            elif not mantenido and h['is_on']:
                pulso('power_off', ahora); t_cmd['power'] = ahora

        # --- paro: el E-stop sigue al boton ---
        if ('estop_activate' not in pulsos and 'estop_reset' not in pulsos
                and ahora - t_cmd['estop'] > ESPERA):
            if estop_pedido and not h['estop_is_active']:
                pulso('estop_activate', ahora); t_cmd['estop'] = ahora
            elif not estop_pedido and h['estop_is_active']:
                pulso('estop_reset', ahora);    t_cmd['estop'] = ahora

        # --- ejecutar: al presionar, modo auto y luego run ---
        if fresco:
            if r_prev is None:
                r_prev = r_boton            # no ejecutar por un estado previo
            elif r_boton and not r_prev:
                run_estado = 1
            r_prev = r_boton

        if run_estado == 1:
            if h['is_on']:
                pulso('mode_auto', ahora)
                run_estado = 2
                t_run = ahora
            else:
                run_estado = 0              # maquina apagada: se ignora
        elif run_estado == 2:
            if h['is_auto'] and ahora - t_run > 0.3:
                pulso('prog_run', ahora)
                run_estado = 0
            elif ahora - t_run > 2.0:
                run_estado = 0

        # --- motores: seguir la posicion de la simulacion ---
        habilitado = fresco and h['is_on'] and not h['estop_is_active']
        h['habilitado'] = habilitado

        try:
            px = hal.get_value('joint.0.motor-pos-cmd')
            pz = hal.get_value('joint.1.motor-pos-cmd')
        except Exception:
            px = pz = None

        if px is not None:
            sx = int(round(px * PASOS_POR_MM_X))
            sz = int(round(pz * PASOS_POR_MM_Z))
            h['x_pasos'] = sx
            h['z_pasos'] = sz

            if habilitado:
                salto = (prev_x is None
                         or abs(px - prev_x) > SALTO_MM
                         or abs(pz - prev_z) > SALTO_MM)
                cmd = 'S' if (not hab_prev or salto) else 'T'
                ser.write(f'{cmd}{sx},{sz}\n'.encode())
                hab_prev = True
            prev_x, prev_z = px, pz

        if not habilitado and hab_prev:
            ser.write(b'P\n')
            hab_prev = False
except KeyboardInterrupt:
    pass
except Exception:
    traceback.print_exc()
finally:
    try:
        ser.write(b'P\n')
        h['power_off'] = True
        h['estop_activate'] = True
        time.sleep(0.3)
        ser.close()
    except Exception:
        pass
    raise SystemExit
