/* Spanish text for the project page. English lives in index.html and player.js.
 *
 * page:  one list per section. The n-th line replaces the element marked
 *        data-t="section-n" in index.html.
 * words: short texts that player.js writes while the mission plays.
 */
window.ES = {
  page: {
    top: [
      "Un vehículo de transporte que sabe<br>cuándo no moverse",
      "Un prototipo de software de la lógica de control de un AGV: sin vehículo físico y con sensores simulados. Acepta una misión de transporte, sigue una ruta de 40&nbsp;m dentro de la planta, reacciona a los obstáculos en tres niveles y entra en un estado seguro cuando un sensor, la batería o el motor indican que algo anda mal.",
      "Ver el repositorio",
      "Documento de arquitectura"
    ],
    replay: [
      "Obstáculo", "Normal", "Falla de sensor", "Batería baja", "Motor caliente",
      "Este navegador no puede mostrar la vista 3D. Las lecturas y la línea de tiempo de abajo sí funcionan.",
      "Seguir", "Desde arriba", "Desde el AGV",
      "Posición", "Velocidad", "Distancia libre", "Batería", "Temp. del motor",
      "Esto es una grabación, no una corrida en vivo. La posición, la velocidad, el estado, los sensores y los eventos vienen de los registros en <code>examples/scenarios/</code>, creados por <code>src/main.py</code>; el movimiento entre dos ciclos de 0.1&nbsp;s se calcula para que se vea continuo. El almacén, el brazo robótico y el operador son ilustración. Arrastra la escena para mirar alrededor."
    ],
    problem: [
      "01 — El problema",
      "Mover material sin que nadie esté vigilando",
      "Una planta necesita mover una tarima de carcasas de 180&nbsp;kg del almacén a la celda de ensamble 3, muchas veces, sin que nadie maneje. El vehículo tiene que recibir una misión, seguir una ruta definida, notar qué hay enfrente y negarse a seguir cuando algo está mal, y todo el tiempo avisar dónde está.",
      "La mayor parte de eso es sencilla. Lo que decide si la planta puede confiar en el vehículo es lo último: <strong>qué hace cuando un sensor deja de responder.</strong>",
      "Contexto", "De dónde viene la idea",
      "En mi proyecto de último año configuré la navegación de un MiR250 para una celda de cosecha y empaque de fresas: mapas, zonas y rutas de transporte entre estaciones. Este prototipo representa la parte de ese vehículo que toma las decisiones.",
      "Alcance", "Qué se simula",
      "Tres sensores, un ciclo de control de 10&nbsp;Hz (10 veces por segundo), una máquina de seis estados, un estado seguro que no se quita solo, y envío de datos por MQTT, HTTP, JSON Lines o la consola. No necesita hardware.",
      "Condición", "Corre en cualquier computadora",
      "La parte principal usa solo la biblioteca estándar de Python. <code>pytest</code> y <code>paho-mqtt</code> son opcionales: uno es para las pruebas y el otro para enviar por MQTT."
    ],
    architecture: [
      "02 — Arquitectura",
      "Cuatro módulos, dependencias en una sola dirección",
      "El controlador no lee ni escribe nada fuera de sí mismo. Gracias a esa regla, 45 pruebas corren en 0.2&nbsp;s sin red, sin archivos y sin esperas, y la lógica de seguridad se puede revisar directamente en vez de adivinarla en los registros.",
      "Módulo", "Se encarga de", "A propósito, no",
      "Simular, validar, filtrar con mediana y provocar fallas", "Sabe de estados ni de misiones",
      "Misión, vigilancia de seguridad, máquina de estados y movimiento", "Lee ni escribe nada externo",
      "Formas de enviar los datos y nombres de los temas MQTT", "Sabe qué significan los datos",
      "Conectar todo, escenarios, comandos y resumen final", "Contiene lógica de control",
      "Un ciclo de control, 10 veces por segundo",
      "El paso 4 va antes que el paso 5 en todos los ciclos, sin excepción. La seguridad no es una parte de la navegación: se navega solo cuando la seguridad no tiene nada que decir."
    ],
    obstacles: [
      "03 — Respuesta a obstáculos",
      "Tres distancias, porque una sola nunca funciona bien",
      "Con una sola distancia, el vehículo se detiene a cada rato (si es grande) o demasiado tarde (si es pequeña). Para separar comodidad de seguridad se necesitan tres.",
      "Se recupera solo", "Que una persona cruce el pasillo no es una falla",
      "En <code>OBSTACLE_STOP</code> el vehículo espera y sigue solo cuando el camino queda libre. La gente cruza frente a los AGV todo el día; si eso fuera una falla, el vehículo no serviría.",
      "No se quita solo", "A menos de 0.6 m, pasó algo inesperado",
      "El vehículo ya debió detenerse a 1.5 m. Un obstáculo tan cerca no se detectó a tiempo o apareció de repente, así que se queda detenido y espera a una persona en vez de adivinar."
    ],
    safety: [
      "04 — Estado seguro",
      "Por qué es un estado seguro y no una pausa",
      "Qué lo activa", "Límite", "Razón",
      "Obstáculo demasiado cerca", "Suposición de diseño: demasiado cerca para seguir sin una persona",
      "Sensor inválido, seguido", "El vehículo va a ciegas",
      "Batería muy baja", "Debe quedar carga para detenerse con control",
      "Temperatura del motor", "Daño por calor y riesgo de incendio",
      "Propiedad 01", "Inmediato",
      "La velocidad se pone en cero antes de cualquier otra lógica en ese ciclo.",
      "Propiedad 02", "No se quita solo",
      "Aunque todo vuelva a la normalidad, el vehículo no arranca. Se comprobó con 50 ciclos sanos después de la falla: sigue detenido.",
      "Propiedad 03", "Lo quita una persona",
      "Solo <code>reset()</code> lo quita, y la misión se cancela para que un transporte a medias nunca siga sin avisar.",
      "Por qué cinco ciclos y no uno",
      "Perder una lectura es normal en una red industrial. Detener una carga de 180&nbsp;kg cada vez que una llega tarde haría inútil al vehículo, así que el controlador tolera hasta cuatro lecturas inválidas seguidas por sensor. Si el que falla es el LiDAR, el vehículo baja a 0.4&nbsp;m/s desde la primera lectura perdida, o sigue detenido si ya lo estaba, y la quinta activa el estado seguro. Estos límites son suposiciones de diseño para esta simulación, no distancias de frenado medidas; en un vehículo real habría que validarlos con su carga y velocidad."
    ],
    results: [
      "05 — Resultados",
      "Cinco escenarios que se pueden repetir",
      "Con el mismo <code>--seed</code>, cada corrida da siempre lo mismo, así que estos números se pueden repetir exactamente con el código del repositorio.",
      "Escenario", "Estado final", "Posición", "Qué pasó",
      "Entregó en 33.3 s de tiempo simulado",
      "Bajó la velocidad a 2.86 m, se detuvo a 1.49 m y siguió cuando quedó libre",
      "Bajó la velocidad en la primera lectura perdida del LiDAR y se detuvo en la quinta",
      "La batería llegó al límite de 12 %",
      "El motor llegó a 85.2 °C",
      "Datos enviados, una línea por ciclo (resumida)",
      "Pruebas",
      "<strong>30 pruebas del controlador</strong>: misión, navegación, las tres distancias, todo lo que activa el estado seguro, que no se quite solo, el reinicio por el operador y los reportes",
      "<strong>15 pruebas de sensores</strong>: filtro de mediana, fallas y recuperación, lecturas fuera de rango o trabadas, y los modelos de batería y temperatura",
      "Los dos casos que definieron el diseño: <em>una lectura perdida contra cinco</em>, y <em>que los sensores sanos no arranquen un vehículo en estado seguro</em>",
      "Una prueba de cerca",
      "Un obstáculo a 0.3&nbsp;m activa el paro de emergencia. Después todos los sensores leen bien durante 50 ciclos, y el vehículo debe seguir sin moverse."
    ],
    limits: [
      "06 — Límites reales",
      "Lo que este prototipo no hace",
      "<strong>Ruta en una dimensión.</strong> La posición es la distancia sobre un camino definido, no una pose (x, y, θ). No planea rutas, no se localiza y no coordina varios vehículos.",
      "<strong>Sensores simulados.</strong> El ruido y la temperatura son creíbles, pero no están calibrados con un equipo real.",
      "<strong>Obstáculos quietos.</strong> Para una persona que camina hacia el vehículo se necesitaría la velocidad relativa y el tiempo hasta el choque, no una distancia fija.",
      "<strong>No va a cargarse.</strong> Con batería baja entra en estado seguro en vez de ir a una estación de carga.",
      "<strong>Límites fijos.</strong> Las distancias son constantes elegidas. No se calculan con la velocidad ni con la carga, ni están validadas en un vehículo real.",
      "<strong>Un solo vehículo.</strong> No hay fila de misiones ni coordinación, y MQTT envía con QoS 0, sin reconexión, y no se ha probado con un broker real."
    ],
    run: [
      "07 — Cómo correrlo",
      "Tres comandos",
      "Para enviar a un broker real: inicia Mosquitto, suscríbete con <code>mosquitto_sub -t 'agv/#' -v</code> y corre el programa con <code>--transport mqtt</code>."
    ],
    footer: [
      "Hecho con Python, pytest y paho-mqtt · Página en GitHub Pages · Las herramientas de IA usadas están en el <a href=\"https://github.com/itzelhdzzv/agv-technical-assessment#9-ai-tools-used\">README del repositorio</a>."
    ]
  },
  cycle: `sensors.read_all(ctx)      1. simula el valor de cada sensor
                           2. valida     rango · sin señal · trabado
                           3. filtra     mediana de 5 lecturas
       │
       ▼
controller.step(readings)  4. SEGURIDAD primero: manda sobre todo
                           5. máquina de estados: fija la velocidad
                           6. calcula la posición: ¿ya llegó?
       │
       ▼
bus.telemetry(status)      7. envía datos y eventos`,
  words: {
    "NAVIGATING": "AVANZANDO", "SLOWING": "BAJANDO LA VELOCIDAD",
    "OBSTACLE STOP": "DETENIDO POR OBSTÁCULO", "ARRIVED": "LLEGÓ",
    "EMERGENCY STOP": "PARO DE EMERGENCIA",
    "Path clear, cruising at 1.2 m/s": "Camino libre, avanza a 1.2 m/s",
    "Obstacle within 3.0 m, reduced to 0.4 m/s": "Hay algo a menos de 3.0 m, baja a 0.4 m/s",
    "Obstacle within 1.5 m, holding position": "Hay algo a menos de 1.5 m, espera sin moverse",
    "Pallet delivered at ASSEMBLY_CELL_3": "Tarima entregada en la celda de ensamble 3",
    "Safe state, latched until an operator resets": "Estado seguro: solo un operador puede quitarlo",
    "MISSION_ACCEPTED": "Misión aceptada", "STATE_CHANGE": "Cambió de estado",
    "OBSTACLE_CLEARED": "Quitaron el obstáculo", "MISSION_COMPLETE": "Misión terminada",
    "SAFE_STATE": "Entró en estado seguro", "BATTERY_LOW": "Aviso: batería baja",
    "TEMP_HIGH": "Aviso: motor caliente",
    "Sensor 'lidar_front' invalid for 5 consecutive cycles (NO_SIGNAL)": "El LiDAR falló 5 veces seguidas (sin señal)",
    "no signal": "sin señal", "LiDAR: no signal": "LiDAR: sin señal", "clear": "libre", "tick": "ciclo",
    "PAUSE": "PAUSA", "PLAY": "VER", "REPLAY": "REPETIR",
    "recorded telemetry": "datos grabados"
  },
  /* reasons that carry a number */
  patterns: [
    [/^LiDAR not answering: failed reading (\d) of 5$/, "El LiDAR no responde: lectura fallida $1 de 5"],
    [/^Battery critically low \((.*)\)$/, "Batería demasiado baja ($1)"],
    [/^Motor temperature (.*) C above limit$/, "Motor a $1 °C, arriba del límite"],
    [/^Obstacle at (.*) m \(emergency threshold\)$/, "Obstáculo a $1 m, límite de emergencia"]
  ]
};
