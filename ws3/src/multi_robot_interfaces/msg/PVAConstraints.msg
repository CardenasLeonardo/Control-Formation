string id_robot

float64[] a
float64[] b
float64[] c

float64 v_meta
float64 w_meta

float64 v_estrella
float64 w_estrella

bool en_deadlock

# Estrategia de bordeo (solo válidos si en_deadlock=true y tiene_arista=true)
int32 dir_busqueda

bool    tiene_arista
float64 arista_v_sel
float64 arista_w_sel
float64 arista_v_otro
float64 arista_w_otro

# Coeficientes (A,B,C) de la restricción rastreada — la línea que se
# pinta distinta entre todas las de a[]/b[]/c[] en el plot.
float64 restriccion_a
float64 restriccion_b
float64 restriccion_c

float64 v_z
float64 v_z_anterior

# Lecturas del LIDAR usadas por build_constraints (mismo submuestreo
# por n_rayos_usados), para el radar en pva_plotter — distancia real
# recortada a d_influencia y su ángulo correspondiente, índice a índice.
float64[] rayos_distancia
float64[] rayos_angulo
float64 d_seguro
float64 d_influencia
