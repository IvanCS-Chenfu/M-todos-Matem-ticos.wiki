<a id="grafos-3"></a>

# Grafos (3)

> **Continuación:** esta página desarrolla **4–5.2 · Robótica e inicio de optimización**. El índice maestro está en [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos).

## ⬅️ Páginas anteriores

- [Grafos — 1–3.4 · Fundamentos, representación y primeros algoritmos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(2) — 3.5–3.10 · Algoritmos avanzados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

## ➡️ Páginas siguientes

- [Grafos-(4) — 5.3–5.7 · Coste, incertidumbre y optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(5) — 6–6.3 · Introducción a Graph SLAM, pose graph y loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(6) — 6.4–6.7 · Landmarks, asociación de datos y robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(7) — 6.8–8.10 · Multi-robot, herramientas, ejercicios y Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

<a id="indice-grafos-3"></a>

## 📑 Índice de esta página

- [4. Grafos aplicados a robótica](#4-grafos-aplicados-a-robotica)
  - [4.1. Por qué los grafos son importantes en robótica](#4-1-por-que-los-grafos-son-importantes-en-robotica)
  - [4.2. Grafos para navegación](#4-2-grafos-para-navegacion)
  - [4.3. Grafos para planificación de movimiento](#4-3-grafos-para-planificacion-de-movimiento)
  - [4.4. Grafos para planificación de tareas](#4-4-grafos-para-planificacion-de-tareas)
  - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)
- [5. Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
  - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
  - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)

<a id="4-grafos-aplicados-a-robotica"></a>

# 4. Grafos aplicados a robótica

## Bibliografía y enlaces de interés

- [Steven M. LaValle — Planning Algorithms](https://lavalle.pl/planning/) — Referencia general sobre planificación discreta, planificación de movimiento y algoritmos empleados en robótica.
- [Nav2 — Selecting a Planning Algorithm](https://docs.nav2.org/setup_guides/algorithm/select_algorithm.html) — Documentación de ROS 2/Nav2 sobre planificadores basados en Dijkstra, A*, Theta* y otras técnicas.
- [Semantic Mapping for Mobile Robotics Tasks: A Survey](https://doi.org/10.1016/j.robot.2014.12.006) — Revisión sobre mapas semánticos, mapas topológicos, navegación y representación de conocimiento.
- [A Survey of Semantic Reasoning Frameworks for Robotic Systems](https://doi.org/10.1016/j.robot.2022.104294) — Revisión sobre representación y razonamiento de conocimiento en sistemas robóticos.
- [Semantics for Robotic Mapping, Perception and Interaction: A Survey](https://arxiv.org/abs/2101.00443) — Visión general del uso de información semántica en percepción, mapas, navegación e interacción robótica.


Los grafos son una herramienta especialmente útil en robótica porque permiten representar sistemas formados por muchas entidades relacionadas.

Un robot no trabaja únicamente con valores aislados. Trabaja con relaciones como:

```text
una pose está conectada con la siguiente
un lugar conduce a otro
una tarea depende de otra
un sensor observa un objeto
un robot se comunica con otro
una configuración puede transformarse en otra
```

Estas relaciones pueden representarse mediante:

```text
vértices
+
aristas
```

A partir de esta representación es posible aplicar algoritmos de búsqueda, planificación, optimización, asignación, conectividad, estimación, coordinación y toma de decisiones.

En esta parte del temario se estudiará cómo aparecen los grafos en problemas robóticos reales. Los conceptos matemáticos vistos anteriormente se reutilizarán con nuevas interpretaciones.

```text
BFS y Dijkstra
→ navegación y búsqueda de rutas

A*
→ planificación informada

DAG
→ dependencias entre tareas

Flujo máximo
→ asignación y distribución de recursos

Centralidad
→ lugares importantes y nodos de comunicación

Optimización de grafos
→ SLAM y estimación de poses
```

> **Idea principal de la sección 4:**  
> En robótica, un grafo no es solo una estructura abstracta. Es una representación computacional de lugares, poses, configuraciones, tareas, objetos, observaciones y relaciones físicas o lógicas.

---

## 🧠 Mapa del apartado

```mermaid
flowchart LR
    SEC4["4. Grafos aplicados a robótica"]
    SEC4 --> S41["4.1. Importancia en robótica"]
    SEC4 --> S42["4.2. Navegación"]
    SEC4 --> S43["4.3. Planificación de movimiento"]
    SEC4 --> S44["4.4. Planificación de tareas"]
    SEC4 --> S45["4.5. Grafos de conocimiento y semánticos"]

    click S41 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-1-por-que-los-grafos-son-importantes-en-robotica" "Ir a 4.1"
    click S42 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-2-grafos-para-navegacion" "Ir a 4.2"
    click S43 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento" "Ir a 4.3"
    click S44 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas" "Ir a 4.4"
    click S45 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos" "Ir a 4.5"
```

---

---

<a id="4-1-por-que-los-grafos-son-importantes-en-robotica"></a>

## 4.1. Por qué los grafos son importantes en robótica

La robótica combina percepción, movimiento, planificación, control, comunicación, estimación y toma de decisiones.

En todos estos problemas aparecen dos elementos fundamentales:

```text
entidades
+
relaciones entre entidades
```

Un grafo proporciona una forma natural de representar ambos elementos.

```text
vértices
→ entidades, estados, poses, lugares, tareas, objetos o robots

aristas
→ conexiones, movimientos, mediciones, dependencias, observaciones o comunicaciones
```

Esta representación permite transformar un problema robótico complejo en una estructura matemática sobre la que pueden aplicarse algoritmos conocidos.

Ejemplos:

```text
Mapa de navegación
→ lugares conectados por caminos

Planificación de movimiento
→ configuraciones conectadas por movimientos válidos

SLAM
→ poses conectadas por mediciones relativas

Manipulación
→ estados del robot conectados por acciones

Percepción
→ objetos conectados por relaciones espaciales

Misión
→ tareas conectadas por dependencias

Multi-robot
→ robots conectados por comunicación o cooperación
```

> **Idea principal:**  
> Los grafos son importantes en robótica porque permiten representar no solo los elementos de un sistema, sino también las relaciones que hacen que esos elementos formen un problema completo.

---

### 4.1.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC4["4. Grafos aplicados a robótica"]
    SEC41["4.1. Por qué los grafos son importantes en robótica"]

    SEC4 --> SEC41

    SEC41 --> MODEL["Modelado de entidades y relaciones"]
    SEC41 --> NAV["Navegación"]
    SEC41 --> PLAN["Planificación"]
    SEC41 --> PER["Percepción"]
    SEC41 --> MAN["Manipulación"]
    SEC41 --> TASK["Tareas y comportamiento"]
    SEC41 --> SLAM["SLAM y estimación"]
    SEC41 --> MULTI["Sistemas multi-robot"]
    SEC41 --> SEM["Conocimiento semántico"]
    SEC41 --> ROS["ROS 2 y arquitectura"]
    SEC41 --> CODE["Código, imagen y vídeo"]

    MODEL --> NODE["Qué representa un vértice"]
    MODEL --> EDGE["Qué representa una arista"]
    NAV --> TOPO["Mapas topológicos"]
    PLAN --> SEARCH["Búsqueda sobre estados"]
    PER --> SCENE["Grafos de escena"]
    MAN --> CONF["Espacio de configuraciones"]
    SLAM --> FACTOR["Grafos de factores y poses"]
    MULTI --> COMM["Comunicación y coordinación"]
    SEM --> KNOW["Grafos de conocimiento"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC4,SEC41 section;
    class MODEL,NAV,PLAN,PER,MAN,TASK,SLAM,MULTI,SEM,ROS,CODE,NODE,EDGE,TOPO,SEARCH,SCENE,CONF,FACTOR,COMM,KNOW item;

    click SEC4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-grafos-aplicados-a-robótica" "Ir a 4. Grafos aplicados a robótica"
    click SEC41 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#41-por-qué-los-grafos-son-importantes-en-robótica" "Ir a 4.1"
    click MODEL "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#414-la-robótica-como-un-problema-de-entidades-y-relaciones" "Ir al modelado"
    click NODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#416-qué-puede-representar-un-vértice" "Ir a los vértices"
    click EDGE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#417-qué-puede-representar-una-arista" "Ir a las aristas"
    click NAV "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4113-navegación" "Ir a navegación"
    click PLAN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4116-planificación-de-movimiento" "Ir a planificación"
    click PER "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4119-percepción-y-grafos-de-escena" "Ir a percepción"
    click MAN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4122-manipulación-robótica" "Ir a manipulación"
    click TASK "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4125-tareas-misiones-y-comportamiento" "Ir a tareas"
    click SLAM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4128-slam-y-estimación" "Ir a SLAM"
    click MULTI "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4133-sistemas-multi-robot" "Ir a multi-robot"
    click SEM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos" "Ir a grafos semánticos"
    click ROS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4138-relacion-con-ros-2" "Ir a ROS 2"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4148-código-del-apartado" "Ir al código"
```

---

### 4.1.2. Objetivo del apartado

El objetivo es comprender por qué los grafos aparecen de forma recurrente en robótica y cómo una misma estructura matemática puede representar problemas muy diferentes.

Al finalizar deberías poder responder a preguntas como:

- ¿Por qué un robot necesita representar relaciones?
- ¿Qué puede representar un vértice?
- ¿Qué puede representar una arista?
- ¿Qué diferencia existe entre un mapa métrico y uno topológico?
- ¿Cómo se convierte un entorno en un grafo de navegación?
- ¿Cómo se representa la planificación de movimiento?
- ¿Qué relación existe entre grafos y espacio de configuraciones?
- ¿Cómo puede representarse una escena mediante objetos y relaciones?
- ¿Cómo se modelan las dependencias entre tareas?
- ¿Qué representa un vértice en un grafo de poses?
- ¿Qué representa una arista en Graph SLAM?
- ¿Por qué los ciclos son útiles en SLAM?
- ¿Qué es un grafo de factores?
- ¿Cómo aparecen grafos en la fusión sensorial?
- ¿Cómo se representa una red de comunicación multi-robot?
- ¿Cómo se asignan tareas mediante grafos?
- ¿Qué es un grafo semántico?
- ¿Qué relación existe entre ROS 2 y los grafos?
- ¿Cómo elegir el tipo de grafo adecuado?
- ¿Qué ventajas y limitaciones tiene esta abstracción?

---

### 4.1.3. Motivación: un robot trabaja con relaciones

Un robot no percibe elementos completamente aislados.

Percibe relaciones como:

```text
la puerta está junto a la pared
el objeto está sobre la mesa
la habitación está conectada con el pasillo
la pose actual depende de la pose anterior
la cámara observa un landmark
una tarea requiere que otra haya terminado
un robot puede comunicarse con otro
```

Estas relaciones son tan importantes como las entidades.

Ejemplo:

```text
Mesa
Objeto
Robot
Habitación
```

La lista anterior describe elementos, pero no explica cómo interactúan.

Al añadir relaciones:

```text
Objeto ─ está sobre → Mesa
Robot ─ está dentro → Habitación
Robot ─ observa → Objeto
Habitación ─ conectada con → Pasillo
```

aparece una estructura útil para razonar.

El grafo convierte una colección de datos en una representación relacional.

---

### 4.1.4. La robótica como un problema de entidades y relaciones

Muchos problemas robóticos pueden expresarse como:

```text
conjunto de entidades
+
conjunto de relaciones
+
objetivo
```

Ejemplo de navegación:

```text
entidades
→ lugares

relaciones
→ caminos transitables

objetivo
→ llegar a un destino
```

Ejemplo de SLAM:

```text
entidades
→ poses y landmarks

relaciones
→ mediciones

objetivo
→ estimar estados consistentes
```

Ejemplo de tareas:

```text
entidades
→ acciones

relaciones
→ dependencias

objetivo
→ encontrar una secuencia válida
```

La estructura matemática puede ser similar, aunque la interpretación cambie.

---

### 4.1.5. El significado depende del modelo

Un vértice no significa siempre lo mismo. Una arista tampoco.

| Aplicación | Vértice | Arista |
|---|---|---|
| Navegación | Lugar | Camino transitable |
| Planificación | Estado | Movimiento posible |
| Manipulación | Configuración | Acción o transición |
| SLAM | Pose o landmark | Medición |
| Tareas | Acción | Dependencia |
| Percepción | Objeto | Relación espacial |
| Multi-robot | Robot | Comunicación |
| Conocimiento | Concepto | Relación semántica |
| ROS 2 | Nodo computacional | Comunicación lógica |

Antes de aplicar un algoritmo debe definirse con precisión qué representa cada elemento.

---

### 4.1.6. Qué puede representar un vértice

Un vértice puede representar:

- una pose;
- una posición;
- una orientación;
- una habitación;
- una intersección;
- una celda;
- una configuración articular;
- un estado dinámico;
- una observación;
- un landmark;
- un objeto;
- una tarea;
- una acción;
- un robot;
- un sensor;
- un concepto;
- una región;
- un submapa.

Ejemplo:

```text
v_i = (x_i, y_i, θ_i)
```

puede representar una pose bidimensional.

Otro ejemplo:

```text
q_i = (q₁, q₂, ..., q_n)
```

puede representar una configuración de un manipulador.

El identificador del vértice y su estado asociado no deben confundirse.

```text
identificador
→ permite referirse al nodo

estado
→ contiene la información robótica
```

---

### 4.1.7. Qué puede representar una arista

Una arista puede representar:

- una conexión física;
- un movimiento permitido;
- una transición;
- una medición relativa;
- una observación;
- una dependencia;
- una comunicación;
- una compatibilidad;
- una restricción;
- una relación semántica;
- una transformación geométrica.

Ejemplo de navegación:

```text
A — B
```

puede indicar que existe un camino entre dos lugares.

Ejemplo de SLAM:

```text
x_i ─ z_ij → x_j
```

puede indicar una medición relativa entre poses.

Ejemplo de tareas:

```text
A → B
```

puede significar que `A` debe terminar antes que `B`.

---

### 4.1.8. Atributos de vértices y aristas

#### Atributos de vértices

- coordenadas;
- orientación;
- velocidad;
- clase semántica;
- nivel de batería;
- estado de una tarea;
- robot responsable;
- incertidumbre;
- tiempo.

#### Atributos de aristas

- distancia;
- tiempo;
- energía;
- riesgo;
- capacidad;
- confianza;
- covarianza;
- transformación;
- probabilidad;
- disponibilidad.

Ejemplo:

```text
Pasillo A → Pasillo B
distancia = 7,4 m
tiempo estimado = 12 s
riesgo = 0,15
```

El algoritmo debe interpretar correctamente cada atributo.

---

### 4.1.9. Grafos dirigidos y no dirigidos

#### Grafo no dirigido

Se utiliza cuando la relación es simétrica.

```text
A — B
```

Puede representar proximidad, conexión física bidireccional, comunicación simétrica o similitud.

#### Grafo dirigido

Se utiliza cuando la relación tiene sentido.

```text
A → B
```

Puede representar movimiento permitido solo en una dirección, dependencia, observación, flujo de información o transición.

La dirección debe pertenecer al significado del problema, no a una decisión estética.

---

### 4.1.10. Grafos ponderados

Una arista puede tener un peso:

```text
w(u, v)
```

En robótica puede representar:

- distancia;
- duración;
- energía;
- riesgo;
- probabilidad;
- error;
- confianza;
- capacidad;
- coste de maniobra.

Debe explicarse:

```text
qué significa el peso
si se minimiza o maximiza
si es aditivo
si puede ser negativo
si cambia con el tiempo
```

Una distancia y una confianza no se utilizan de la misma forma.

---

### 4.1.11. Grafos estáticos y dinámicos

Un grafo estático conserva sus vértices y aristas durante el cálculo.

Un grafo dinámico puede cambiar debido a:

- obstáculos que bloquean caminos;
- robots que entran o salen;
- nuevos landmarks;
- pérdida de comunicaciones;
- tareas completadas;
- puertas que se abren;
- objetos que se mueven;
- nuevas observaciones.

Un algoritmo robótico puede necesitar actualizar el grafo y recalcular solo la parte afectada.

---

### 4.1.12. Abstracción: simplificar sin perder lo importante

Un grafo no representa necesariamente todos los detalles físicos.

```text
Habitación A — Pasillo — Habitación B
```

puede ignorar geometría exacta, anchura, obstáculos móviles y dinámica.

Esta simplificación es útil para preguntar:

```text
¿existe una ruta entre las habitaciones?
```

Puede ser insuficiente para preguntar:

```text
¿puede atravesar el pasillo un robot de 1,2 m de ancho?
```

La calidad del modelo depende de conservar la información necesaria para la tarea.

---

### 4.1.13. Navegación

En navegación, los vértices pueden representar lugares:

```text
entrada
pasillo
habitación
ascensor
estación de carga
```

Las aristas representan conexiones transitables.

Los pesos pueden representar distancia, tiempo, energía, riesgo o congestión.

Después pueden aplicarse BFS, Dijkstra, A* y algoritmos de conectividad.

---

### 4.1.14. Mapas métricos y mapas topológicos

#### Mapa métrico

Representa geometría detallada mediante rejillas, nubes de puntos, mapas de características o mallas.

#### Mapa topológico

```text
vértice
→ región o lugar significativo

arista
→ posibilidad de desplazamiento
```

Los dos tipos pueden combinarse:

```text
grafo topológico
→ selecciona habitaciones y pasillos

mapa métrico local
→ genera la trayectoria concreta
```

---

### 4.1.15. De una rejilla a un grafo

Una rejilla de ocupación puede interpretarse como un grafo.

```text
celda libre
→ vértice

movimiento permitido entre celdas
→ arista
```

Los obstáculos no se convierten en vértices transitables.

El coste puede depender de longitud, proximidad a obstáculos, pendiente, terreno o riesgo.

---

### 4.1.16. Planificación de movimiento

En planificación de movimiento, un vértice representa un estado del robot y una arista una transición válida.

```text
q_i → q_j
```

puede indicar que el robot puede desplazarse entre ambas configuraciones sin colisionar.

La planificación busca un camino desde el estado inicial hasta el estado objetivo.

---

### 4.1.17. Espacio de configuraciones

Para un manipulador:

```text
q = (q₁, q₂, ..., q_n)
```

Cada punto representa una postura completa.

Un grafo de planificación puede construirse mediante muestras:

```text
muestra válida
→ vértice

conexión local sin colisión
→ arista
```

Este principio aparece en PRM, RRT, RRT*, grafos de visibilidad y lattice planners.

---

### 4.1.18. Búsqueda sobre estados

Una vez construido el grafo, la planificación consiste en encontrar un camino válido y conveniente.

```text
BFS
→ pocos movimientos

Dijkstra
→ mínimo coste acumulado

A*
→ mínimo coste con heurística

D*
→ replanificación ante cambios
```

Un buen algoritmo no corrige automáticamente un grafo mal modelado.

---

### 4.1.19. Percepción y grafos de escena

Una escena puede representarse mediante:

```text
vértices
→ objetos o regiones

aristas
→ relaciones espaciales o semánticas
```

Ejemplo:

```text
Taza ─ sobre → Mesa
Mesa ─ dentro de → Cocina
Robot ─ frente a → Mesa
Puerta ─ conecta → Cocina
```

Esto permite consultar qué objetos hay sobre una mesa, qué habitaciones conecta una puerta o qué elementos están cerca del robot.

---

### 4.1.20. Asociación de datos

En percepción y SLAM aparece la pregunta:

```text
¿esta observación corresponde a un elemento ya conocido?
```

Puede construirse un grafo bipartito:

```text
observaciones
↔
landmarks o detecciones previas
```

Una arista representa compatibilidad y puede ponderarse mediante similitud, distancia, probabilidad o coste.

---

### 4.1.21. Grafos de conocimiento y semántica

Un robot puede necesitar conocimiento no puramente geométrico.

```text
una taza es un recipiente
una cocina contiene electrodomésticos
una puerta conecta habitaciones
```

En un grafo de conocimiento:

```text
vértices
→ conceptos, objetos, lugares o acciones

aristas
→ relaciones semánticas
```

Esto permite integrar percepción, lenguaje, razonamiento, planificación y memoria.

---

### 4.1.22. Manipulación robótica

En manipulación, los grafos pueden representar configuraciones articulares, agarres, contactos, objetos, acciones o secuencias de montaje.

```text
objeto sobre mesa
      ↓
objeto agarrado
      ↓
objeto transportado
      ↓
objeto depositado
```

Cada arista puede representar agarrar, soltar, mover, reorientar o insertar.

---

### 4.1.23. Grafos de agarre

Cada vértice puede representar un agarre candidato.

Las aristas pueden indicar:

- posibilidad de cambiar de agarre;
- compatibilidad con una postura;
- transición mediante una superficie;
- accesibilidad.

El peso puede representar estabilidad, esfuerzo, riesgo de colisión o coste de transición.

---

### 4.1.24. Ensamblaje y precedencias

En ensamblaje, algunas operaciones deben preceder a otras.

```text
colocar base
      ↓
insertar soporte
      ↓
atornillar pieza
      ↓
realizar inspección
```

Si no existen ciclos dirigidos, puede utilizarse un DAG y un orden topológico.

---

### 4.1.25. Tareas, misiones y comportamiento

Una misión puede descomponerse en:

```text
explorar
localizar objeto
acercarse
agarrar
transportar
depositar
regresar
```

Las aristas pueden representar precedencia, condición, dependencia de datos, disponibilidad de recursos o sincronización.

---

### 4.1.26. Máquinas de estados

Una máquina de estados puede representarse como un grafo dirigido.

```text
vértice
→ estado

arista
→ transición
```

A diferencia de un DAG, puede contener ciclos porque el robot puede regresar a estados anteriores.

---

### 4.1.27. Árboles de comportamiento y grafos

Los árboles de comportamiento organizan acciones mediante nodos de control y ejecución.

Aunque su estructura principal es un árbol, un sistema completo puede compartir condiciones, recursos, datos y acciones.

Los grafos ayudan a estudiar dependencias, reutilización, flujo de información y recursos compartidos.

---

### 4.1.28. SLAM y estimación

En SLAM, el robot estima simultáneamente su trayectoria y un mapa.

```text
x₀ ─ z₀₁ → x₁ ─ z₁₂ → x₂
│                       │
└────── z₀₂ ────────────┘
```

Los vértices pueden representar poses y las aristas mediciones relativas.

El objetivo no es encontrar un camino, sino ajustar los estados para que sean coherentes con las mediciones.

---

### 4.1.29. Grafo de poses

En un grafo de poses:

```text
x_i
→ pose del robot

z_ij
→ medición relativa entre x_i y x_j
```

Las aristas pueden proceder de odometría, LiDAR, visión, cierres de bucle o correspondencias entre robots.

Cada medición puede incluir una covarianza o matriz de información.

---

### 4.1.30. Cierres de bucle

Un cierre de bucle aparece cuando el robot reconoce un lugar visitado anteriormente.

```text
x₀ → x₁ → x₂ → x₃ → x₄
↑                   │
└──── observación ──┘
```

La nueva restricción permite detectar la deriva acumulada.

En este contexto, los ciclos son útiles. Esto contrasta con un DAG de tareas, donde un ciclo puede representar una dependencia imposible.

---

### 4.1.31. Grafos de factores

Un grafo de factores distingue variables y factores.

Las variables pueden ser poses, landmarks, velocidades, sesgos o calibraciones.

Los factores representan mediciones o restricciones.

```text
x₀ ─ factor de odometría ─ x₁
x₁ ─ factor visual ─ landmark
x₂ ─ factor GPS ─ referencia global
```

---

### 4.1.32. Fusión sensorial

Un sistema puede combinar odometría, IMU, cámara, LiDAR, GPS y landmarks.

```text
IMU
→ relaciona estados consecutivos

GPS
→ conecta una pose con una referencia global

Cámara
→ conecta una pose con landmarks

Cierre de bucle
→ conecta poses alejadas
```

Un grafo de factores permite integrar estas relaciones dentro de una estimación común.

---

### 4.1.33. Sistemas multi-robot

En un sistema multi-robot, los vértices pueden representar robots, poses, submapas, tareas o zonas.

Las aristas pueden representar comunicación, observaciones inter-robot, colaboración, proximidad o transferencia de información.

Los algoritmos de conectividad y centralidad permiten detectar fragmentación y nodos críticos.

---

### 4.1.34. Asignación de tareas

Puede construirse un grafo bipartito:

```text
robots
↔
tareas
```

Una arista indica que un robot puede realizar una tarea.

El peso puede representar tiempo, energía, distancia, prioridad o calidad esperada.

Después pueden aplicarse emparejamiento, flujo máximo o asignación de coste mínimo.

---

### 4.1.35. Coordinación y comunicación

La red de comunicación puede cambiar por distancia, obstáculos, interferencias, batería o ancho de banda.

Un grafo dinámico permite estudiar conectividad, rutas de mensajes, redundancia, nodos críticos, comunidades y tolerancia a fallos.

La conectividad de movimiento y la conectividad de comunicación pueden ser grafos diferentes.

---

### 4.1.36. Grafos semánticos y memoria robótica

Un robot puede combinar geometría y significado.

```text
Cocina
├── contiene → Mesa
├── contiene → Frigorífico
└── conectada con → Pasillo
```

También puede organizar experiencias como un grafo:

```text
vértices
→ episodios, lugares, objetos o eventos

aristas
→ relaciones temporales, espaciales o semánticas
```

---

### 4.1.37. Grafos en aprendizaje automático para robótica

Algunos modelos trabajan directamente con grafos:

- redes neuronales de grafos;
- paso de mensajes;
- clasificación de nodos;
- predicción de relaciones;
- representación de escenas;
- planificación aprendida.

El aprendizaje no elimina la necesidad de definir correctamente el grafo.

---

### 4.1.38. Relación con ROS 2

ROS 2 utiliza un grafo de computación para describir relaciones entre nodos, topics, servicios y acciones.

```text
Nodo cámara
     ↓ imagen
Nodo detector
     ↓ objetos
Nodo planificador
     ↓ objetivo
Nodo controlador
```

No debe confundirse automáticamente un nodo de ROS 2 con un vértice de un grafo matemático, aunque pueda modelarse de esa forma.

---

### 4.1.39. Topics, servicios y acciones como relaciones

#### Topic

```text
publicador → topic → suscriptor
```

#### Servicio

```text
cliente ↔ servidor
```

#### Acción

Representa una tarea de larga duración con objetivo, realimentación, resultado y cancelación.

Estas relaciones pueden analizarse como un grafo para estudiar dependencias y flujo de datos.

---

### 4.1.40. Un mismo robot utiliza varios grafos

Un sistema real puede mantener simultáneamente:

```text
grafo de navegación
grafo de tareas
grafo de poses
grafo de comunicación
grafo semántico
grafo de escenas
grafo de dependencias computacionales
```

Estos grafos no tienen por qué compartir los mismos vértices ni aristas.

---

### 4.1.41. Diferentes escalas de representación

Un entorno puede representarse a varias escalas.

```text
celda
→ pasillo
→ planta
→ edificio
→ objetivo de misión
```

Los grafos permiten construir jerarquías y cambiar de nivel según la decisión.

---

### 4.1.42. Ventajas de utilizar grafos

- separan entidades y relaciones;
- permiten reutilizar algoritmos;
- facilitan la interpretación;
- admiten actualizaciones;
- permiten integrar geometría, semántica y lógica;
- representan sistemas desde distintas escalas;
- ayudan a explicar decisiones.

---

### 4.1.43. Limitaciones de utilizar grafos

Un grafo puede perder información continua como geometría exacta, dinámica, aceleración, contacto o deformaciones.

También puede crecer demasiado:

```text
muchos estados
→ muchos vértices

muchas relaciones
→ muchas aristas
```

La abstracción debe equilibrar detalle y eficiencia.

---

### 4.1.44. Cómo elegir vértices y aristas

Para los vértices conviene preguntar:

```text
¿Qué entidades necesitan conservar un estado propio?
```

Para las aristas:

```text
¿Qué relación permite, mide o restringe el problema?
```

También debe decidirse si la relación es dirigida, ponderada, dinámica, probabilística o incierta.

---

### 4.1.45. Cómo elegir el algoritmo

| Pregunta | Algoritmo o familia |
|---|---|
| ¿Existe conexión? | BFS, DFS, componentes |
| ¿Cuál es la ruta más barata? | Dijkstra, A* |
| ¿Qué tareas pueden ejecutarse? | Orden topológico |
| ¿Cómo conectar todos los puntos? | Prim, Kruskal |
| ¿Cuánto puede transportarse? | Flujo máximo |
| ¿Qué nodo es importante? | Centralidad, PageRank |
| ¿Qué grupos aparecen? | Comunidades |
| ¿Cómo ajustar poses y mediciones? | Optimización de grafos |
| ¿Cómo asignar robots a tareas? | Emparejamiento, flujo, optimización |

Primero se define el modelo. Después se selecciona el algoritmo.

---

### 4.1.46. Ejemplo integrador

Supongamos un robot que debe recoger una pieza en una fábrica.

Puede utilizar:

```text
grafo de navegación
→ zonas y pasillos

grafo de tareas
→ localizar, navegar, agarrar y depositar

grafo de poses
→ odometría, visión y cierres de bucle

grafo semántico
→ pieza, estación y relaciones

grafo de comunicación
→ robot, estación base y servidor
```

La misión completa no utiliza un único grafo, sino varios modelos relacionados.

---

### 4.1.47. Errores comunes

| Error | Consecuencia |
|---|---|
| No definir qué representa cada vértice | El modelo resulta ambiguo |
| Añadir aristas sin significado | Se introducen relaciones falsas |
| Ignorar la dirección | Se permiten transiciones imposibles |
| Interpretar todo peso como distancia | Se optimiza la magnitud equivocada |
| Confundir coste y confianza | Se interpreta mal la relación |
| Usar un grafo no dirigido para dependencias | Se pierde la precedencia |
| Eliminar ciclos de un grafo de poses | Se pierden cierres de bucle |
| Confundir nodo de ROS 2 y pose | Se mezclan niveles diferentes |
| Convertir cada dato en un vértice | El grafo crece innecesariamente |
| No actualizar el grafo | El robot usa información obsoleta |
| Confundir ruta topológica y trayectoria ejecutable | Puede faltar geometría y control |
| Aplicar un algoritmo correcto a un modelo incorrecto | El resultado es inútil |

---

### 4.1.48. Código del apartado

El ejemplo completo se encuentra en el siguiente script del repositorio:

[Ver `01_grafos_en_robotica.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/01_grafos_en_robotica.py)

Este script construye seis grafos pequeños para mostrar que la misma estructura matemática —vértices y aristas— puede representar problemas robóticos muy diferentes:

- un mapa topológico para navegación;
- un grafo dirigido de dependencias entre tareas;
- un grafo de poses con odometría y cierre de bucle;
- un grafo semántico de objetos, robot y lugares;
- una red de comunicación multi-robot;
- un grafo de configuraciones para planificación de movimiento.

Las funciones que crean los grafos y calculan sus propiedades estructurales son las siguientes:

```python
def crear_grafo_navegacion():
    """
    Crea un mapa topológico.

    Vértices:
        lugares significativos.

    Aristas:
        caminos transitables.

    Pesos:
        distancia aproximada.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "Entrada",
        "Pasillo",
        "Taller",
        "Almacén",
        "Carga",
    ])

    graph.add_edges_from([
        ("Entrada", "Pasillo", {"distance": 4, "label": "camino · 4 m"}),
        ("Pasillo", "Taller", {"distance": 6, "label": "camino · 6 m"}),
        ("Pasillo", "Almacén", {"distance": 5, "label": "camino · 5 m"}),
        ("Almacén", "Carga", {"distance": 3, "label": "camino · 3 m"}),
        ("Taller", "Carga", {"distance": 7, "label": "camino · 7 m"}),
    ])

    positions = {
        "Entrada": (-2.5, 0.0),
        "Pasillo": (-0.8, 0.0),
        "Taller": (1.1, 1.25),
        "Almacén": (1.1, -1.25),
        "Carga": (2.8, 0.0),
    }

    return graph, positions


def crear_grafo_tareas():
    """
    Crea un DAG de tareas robóticas.

    Vértices:
        tareas.

    Aristas:
        relaciones de precedencia.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "Encender",
        "Sensores",
        "Localizar",
        "Planificar",
        "Navegar",
        "Recoger",
    ])

    graph.add_edges_from([
        ("Encender", "Sensores", {"label": "antes de"}),
        ("Sensores", "Localizar", {"label": "habilita"}),
        ("Localizar", "Planificar", {"label": "antes de"}),
        ("Planificar", "Navegar", {"label": "genera ruta"}),
        ("Navegar", "Recoger", {"label": "permite"}),
    ])

    positions = {
        "Encender": (-3.0, 0.0),
        "Sensores": (-1.8, 1.15),
        "Localizar": (-0.6, 0.0),
        "Planificar": (0.7, 1.15),
        "Navegar": (1.9, 0.0),
        "Recoger": (3.1, 1.15),
    }

    return graph, positions


def crear_grafo_poses():
    """
    Crea un pequeño grafo de poses.

    Vértices:
        poses del robot.

    Aristas:
        mediciones relativas.

    La arista x4→x0 representa un cierre de bucle.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "x0",
        "x1",
        "x2",
        "x3",
        "x4",
    ])

    graph.add_edges_from([
        ("x0", "x1", {"label": "odometría"}),
        ("x1", "x2", {"label": "odometría"}),
        ("x2", "x3", {"label": "odometría"}),
        ("x3", "x4", {"label": "odometría"}),
        ("x4", "x0", {"label": "cierre de bucle"}),
    ])

    positions = {
        "x0": (-2.1, -1.1),
        "x1": (-2.0, 1.1),
        "x2": (0.0, 1.65),
        "x3": (2.0, 1.1),
        "x4": (2.1, -1.1),
    }

    return graph, positions


def crear_grafo_semantico():
    """
    Crea un grafo de escena semántico.

    Vértices:
        objetos, robot y lugares.

    Aristas:
        relaciones espaciales o semánticas.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "Robot",
        "Taza",
        "Mesa",
        "Cocina",
        "Puerta",
    ])

    graph.add_edges_from([
        ("Robot", "Taza", {"label": "observa"}),
        ("Taza", "Mesa", {"label": "sobre"}),
        ("Mesa", "Cocina", {"label": "dentro de"}),
        ("Robot", "Cocina", {"label": "está en"}),
        ("Puerta", "Cocina", {"label": "da acceso"}),
    ])

    positions = {
        "Robot": (-2.2, 0.0),
        "Taza": (-0.4, 1.35),
        "Mesa": (1.3, 1.15),
        "Cocina": (1.3, -1.2),
        "Puerta": (-0.5, -1.35),
    }

    return graph, positions


def crear_grafo_multi_robot():
    """
    Crea una red de comunicación multi-robot.

    Vértices:
        robots y estación base.

    Aristas:
        enlaces de comunicación.

    El atributo quality representa la calidad estimada del enlace.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "R1",
        "R2",
        "R3",
        "R4",
        "Base",
    ])

    graph.add_edges_from([
        ("R1", "R2", {"quality": 0.9, "label": "radio · 0,9"}),
        ("R2", "R3", {"quality": 0.7, "label": "radio · 0,7"}),
        ("R2", "R4", {"quality": 0.8, "label": "relé · 0,8"}),
        ("R4", "Base", {"quality": 0.95, "label": "Wi-Fi · 0,95"}),
        ("R3", "Base", {"quality": 0.6, "label": "radio · 0,6"}),
    ])

    positions = {
        "R1": (-2.6, 0.9),
        "R2": (-0.9, 0.9),
        "R3": (0.8, 1.4),
        "R4": (0.5, -0.9),
        "Base": (2.6, -0.1),
    }

    return graph, positions


def crear_grafo_planificacion():
    """
    Crea un grafo de configuraciones.

    Vértices:
        configuraciones válidas del robot.

    Aristas:
        movimientos locales sin colisión.

    El camino destacado conecta la configuración inicial con el objetivo.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "q0",
        "q1",
        "q2",
        "q3",
        "q4",
        "q5",
    ])

    graph.add_edges_from([
        ("q0", "q1", {"cost": 1.0, "label": "giro"}),
        ("q1", "q2", {"cost": 1.2, "label": "extender"}),
        ("q2", "q5", {"cost": 1.0, "label": "aproximar"}),
        ("q0", "q3", {"cost": 1.4, "label": "alternativa"}),
        ("q3", "q4", {"cost": 1.1, "label": "reorientar"}),
        ("q4", "q5", {"cost": 1.3, "label": "aproximar"}),
        ("q2", "q4", {"cost": 0.9, "label": "transición"}),
    ])

    positions = {
        "q0": (-2.7, 0.0),
        "q1": (-1.2, 1.25),
        "q2": (0.5, 1.25),
        "q3": (-1.2, -1.25),
        "q4": (0.5, -1.25),
        "q5": (2.5, 0.0),
    }

    return graph, positions


def analizar_grafo(graph):
    """
    Calcula propiedades estructurales sencillas del ejemplo.
    """

    if graph.is_directed():
        connected = nx.is_weakly_connected(graph)
        acyclic = nx.is_directed_acyclic_graph(graph)
        cycles = 0 if acyclic else len(list(nx.simple_cycles(graph)))
    else:
        connected = nx.is_connected(graph)
        cycles = len(nx.cycle_basis(graph))
        acyclic = cycles == 0

    return {
        "nodes": graph.number_of_nodes(),
        "edges": graph.number_of_edges(),
        "directed": graph.is_directed(),
        "connected": connected,
        "acyclic": acyclic,
        "cycles": cycles,
    }
```

La función `analizar_grafo()` aplica comprobaciones diferentes según el tipo de grafo. En grafos dirigidos utiliza conectividad débil, comprueba si el grafo es un DAG y cuenta los ciclos dirigidos. En grafos no dirigidos comprueba la conectividad y obtiene los ciclos mediante una base de ciclos.

Los resultados estructurales de los seis ejemplos son:

| Ejemplo | Tipo | Vértices | Aristas | Conexo | Estructura |
|---|---:|---:|---:|---:|---|
| Navegación | No dirigido | 5 | 5 | Sí | 1 ciclo |
| Planificación de tareas | Dirigido | 6 | 5 | Sí | Acíclico, es un DAG |
| Grafo de poses | Dirigido | 5 | 5 | Sí | 1 ciclo dirigido, producido por el cierre de bucle |
| Percepción semántica | Dirigido | 5 | 5 | Sí | Acíclico |
| Coordinación multi-robot | No dirigido | 5 | 5 | Sí | 1 ciclo |
| Planificación de movimiento | No dirigido | 6 | 7 | Sí | 2 ciclos independientes |

Aunque todos los ejemplos se almacenan mediante objetos de NetworkX, el significado de los vértices, las aristas y sus atributos cambia en cada caso. Por ejemplo, el atributo de una arista puede representar una distancia, una precedencia, una medición relativa, una relación semántica, la calidad de una comunicación o el coste de un movimiento.

---

### 4.1.49. Resultado visual

[![Comparación de grafos aplicados a robótica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/01_grafos_en_robotica.png)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/04_robotica/01_grafos_en_robotica.png)

La imagen compara seis aplicaciones robóticas de los grafos en una única figura. En cada panel se indica qué representan los vértices, qué representan las aristas y qué tipo de problema puede resolverse sobre ese modelo.

En **navegación**, los vértices son lugares y las aristas son caminos ponderados por distancia. En **planificación de tareas**, las aristas dirigidas expresan precedencias entre acciones. El **grafo de poses** representa mediciones de odometría y destaca el cierre de bucle que conecta la pose final con la inicial. El **grafo semántico** relaciona el robot, los objetos y los lugares de una escena. La red **multi-robot** representa enlaces de comunicación con distinta calidad. Finalmente, el grafo de **planificación de movimiento** conecta configuraciones válidas mediante movimientos locales.

La codificación visual es común a los seis paneles: los vértices azules son vértices ordinarios; los vértices naranjas destacan estados iniciales, objetivos o elementos especialmente relevantes; las aristas grises representan relaciones normales; y las aristas rojas señalan una ruta, una transición o una restricción especialmente importante, como el cierre de bucle del grafo de poses.

---

### 4.1.50. Relación con optimización, incertidumbre y control

En algunos problemas el grafo define un espacio de búsqueda discreto.

```text
ruta
→ secuencia de vértices
```

En otros define un problema de optimización continua.

```text
grafo de poses
→ variables continuas y errores de medición
```

Las mediciones pueden almacenar covarianza, matriz de información o confianza.

Además, un plan sobre un grafo no ejecuta por sí solo el movimiento:

```text
grafo
→ plan
→ trayectoria
→ referencia
→ controlador
→ actuadores
```

---

### 4.1.51. Relación con tiempo, seguridad y explicabilidad

El tiempo puede representarse como orden, atributo o dimensión del estado.

Los grafos también pueden utilizarse para rutas de evacuación, zonas prohibidas, estados peligrosos, dependencias críticas y redundancia de comunicación.

Además permiten explicar decisiones:

```text
El robot eligió A → C → F
porque su coste era menor
y B → D estaba bloqueada.
```

---

### 4.1.52. Resumen del apartado

Ideas principales:

- La robótica trabaja con entidades y relaciones.
- Los vértices representan entidades o estados.
- Las aristas representan relaciones, mediciones o transiciones.
- El significado depende del modelo.
- Los atributos añaden distancia, riesgo, incertidumbre o capacidad.
- Los grafos pueden ser dirigidos, no dirigidos, ponderados y dinámicos.
- Un grafo es una abstracción y puede perder detalle físico.
- La navegación utiliza lugares y conexiones.
- Una rejilla puede convertirse en un grafo.
- La planificación utiliza estados y movimientos válidos.
- La percepción puede utilizar grafos de escena.
- La manipulación utiliza configuraciones, agarres y acciones.
- Las tareas pueden formar DAG o máquinas de estados con ciclos.
- SLAM utiliza poses y mediciones.
- Los cierres de bucle añaden restricciones útiles.
- Los grafos de factores representan variables y factores.
- Los sistemas multi-robot utilizan grafos de comunicación y asignación.
- Los grafos semánticos añaden significado al entorno.
- ROS 2 puede analizarse mediante un grafo de computación.
- Un robot real utiliza varios grafos simultáneamente.
- La elección del modelo precede a la elección del algoritmo.
- Una ruta topológica no es todavía una trayectoria ejecutable.
- Un algoritmo correcto no compensa un modelo incorrecto.

---

### 4.1.53. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#11-qué-es-un-grafo-y-por-qué-es-útil) | Introduce entidades y relaciones |
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Define vértices, aristas, pesos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Permite elegir la estructura adecuada |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta rutas y conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Permite implementar los modelos robóticos |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Se aplica a rutas de coste mínimo |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Se aplica a planificación informada |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Modela dependencias entre tareas |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Ayuda en asignación y capacidad |
| [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades) | Analiza lugares, enlaces y grupos |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Desarrolla mapas topológicos y rutas |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Desarrolla estados y transiciones |
| [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas) | Profundiza en comportamiento robótico |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Desarrolla la optimización de poses |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#6-8-slam-multi-robot) | Combina submapas, robots y comunicación |

---

### 4.1.54. Siguiente lectura recomendada

Después de comprender por qué los grafos son importantes en robótica, las siguientes lecturas recomendadas son:

1. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación)  
   Para estudiar cómo representar lugares, conexiones y rutas.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para transformar configuraciones y movimientos en un problema de búsqueda.

3. [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)  
   Para representar comportamiento, eventos y transiciones.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam)  
   Para estudiar cómo las mediciones forman un problema de optimización.

> **Idea de continuidad:**  
> Este apartado ha mostrado que los grafos aparecen en muchas capas de un robot. El siguiente apartado se centrará en uno de sus usos más directos: representar lugares y calcular rutas de navegación.

---

---

<a id="4-2-grafos-para-navegacion"></a>

## 4.2. Grafos para navegación

Los grafos proporcionan una forma natural de representar los lugares por los que puede desplazarse un robot y las conexiones que existen entre ellos. En este modelo, los **vértices** representan lugares, zonas o posiciones relevantes, mientras que las **aristas** representan desplazamientos que el robot puede realizar.

La utilidad del grafo no está únicamente en dibujar el entorno. Una vez construido, permite comprobar qué lugares son accesibles, comparar rutas, asignar costes a los movimientos, evitar zonas bloqueadas y calcular un camino desde una posición inicial hasta un objetivo.

```mermaid
flowchart LR
    A["4.2. Grafos para navegación"]
    B["Representación del entorno"]
    C["Costes y rutas"]
    D["Dijkstra y A*"]
    E["Obstáculos y replanificación"]
    F["ROS 2, Nav2 y Gazebo"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#425-del-entorno-real-al-grafo"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#429-grafos-ponderados-y-costes"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4221-dijkstra-aplicado-a-navegación"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4226-obstáculos-y-aristas-bloqueadas"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4238-integración-con-ros-2-y-nav2"
```

### 4.2.1. Idea central

Un robot móvil necesita responder continuamente a preguntas como:

- ¿dónde estoy dentro del entorno?;
- ¿a qué lugares puedo llegar desde aquí?;
- ¿qué caminos están disponibles?;
- ¿cuál es la mejor ruta hasta el objetivo?;
- ¿qué debe hacerse si aparece un obstáculo o cambia el coste de una zona?

Un grafo transforma estas preguntas físicas en un problema matemático de conectividad y búsqueda de caminos.

La correspondencia básica es:

| Elemento del entorno | Elemento del grafo |
|---|---|
| Habitación, cruce, pasillo, zona o posición | Vértice |
| Camino transitable entre dos lugares | Arista |
| Distancia, tiempo, energía o riesgo | Peso de la arista |
| Posición actual del robot | Vértice de origen |
| Lugar al que debe llegar | Vértice objetivo |
| Secuencia de desplazamientos | Camino dentro del grafo |

### 4.2.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. representar un entorno sencillo mediante vértices y aristas;
2. distinguir entre un mapa topológico y un mapa métrico;
3. decidir cuándo una arista debe ser dirigida o no dirigida;
4. asignar costes a los desplazamientos;
5. interpretar una ruta como un camino dentro del grafo;
6. comprender cómo Dijkstra y A* calculan rutas;
7. entender cómo se bloquean caminos y se vuelve a planificar;
8. relacionar este modelo con ROS 2, Nav2, Gazebo y los robots móviles.

### 4.2.3. Navegar no es solamente moverse

La navegación robótica combina varios problemas diferentes:

- **localización:** estimar dónde se encuentra el robot;
- **representación del entorno:** disponer de un mapa utilizable;
- **planificación global:** decidir por qué zonas debe pasar;
- **planificación local:** calcular movimientos inmediatos y evitar obstáculos cercanos;
- **control:** ejecutar velocidades y giros;
- **replanificación:** modificar la ruta cuando el entorno cambia.

El grafo se utiliza principalmente para representar la conectividad del entorno y calcular rutas. No sustituye por sí solo a los sensores, al sistema de localización ni al controlador de movimiento.

### 4.2.4. Formulación matemática básica

Un grafo de navegación puede escribirse como:

\[
G=(V,E)
\]

donde:

- \(V\) es el conjunto de vértices o lugares;
- \(E\) es el conjunto de aristas o conexiones transitables.

Si el grafo es ponderado, cada arista tiene asociado un coste:

\[
w(u,v)
\]

que indica el coste de desplazarse desde el vértice \(u\) hasta el vértice \(v\).

### 4.2.5. Del entorno real al grafo

Construir un grafo implica seleccionar qué partes del entorno son importantes para la tarea. No es necesario representar cada centímetro del suelo como un vértice si el robot solamente necesita razonar sobre lugares significativos.

Por ejemplo, en una vivienda pueden elegirse como vértices:

- Entrada;
- Pasillo;
- Cocina;
- Salón;
- Habitación;
- Zona de carga.

Después se añaden aristas únicamente entre lugares conectados por un paso transitable.

```text
Entrada ─── Pasillo ─── Cocina
                │
                ├────── Salón ─── Habitación
                │
                └────── Zona de carga
```

Este modelo no pretende reproducir toda la geometría de la vivienda. Su objetivo es expresar **qué lugares están conectados**.

### 4.2.6. Qué representa un vértice

Un vértice puede representar distintos niveles de detalle:

- una habitación completa;
- una zona de un almacén;
- una intersección entre pasillos;
- una puerta;
- una estación de carga;
- una posición segura de espera;
- un punto de paso o *waypoint*;
- una celda libre de una cuadrícula.

La elección depende del problema. En un mapa topológico, los vértices suelen ser lugares significativos. En una cuadrícula, cada celda transitable puede considerarse un vértice.

### 4.2.7. Información asociada a los vértices

Además de un nombre, cada vértice puede almacenar atributos útiles:

- coordenadas aproximadas;
- tipo de lugar;
- planta o nivel del edificio;
- capacidad de la zona;
- presencia de una estación de carga;
- restricciones de acceso;
- prioridad;
- estado libre, ocupado o reservado;
- identificadores utilizados por el sistema robótico.

Por ejemplo:

```text
Vértice: Zona_carga
Tipo: estación de carga
Posición aproximada: (8.2, 3.5)
Acceso permitido: sí
Capacidad: 1 robot
```

El vértice sigue representando un lugar, pero sus atributos permiten tomar decisiones más completas.

### 4.2.8. Qué representa una arista

Una arista indica que existe una transición válida entre dos vértices. En navegación, esto suele significar que el robot puede desplazarse entre dos lugares sin atravesar paredes ni zonas prohibidas.

Una arista puede representar:

- un pasillo;
- una puerta;
- una rampa;
- un tramo de carretera;
- un ascensor;
- una transición entre dos puntos de paso;
- un movimiento entre dos celdas vecinas.

La existencia de una arista no significa que el desplazamiento sea siempre conveniente. Para expresar su dificultad se utilizan pesos y atributos.

### 4.2.9. Grafos ponderados y costes

En un grafo ponderado, cada arista tiene un coste. El valor más sencillo es la distancia, pero no es la única posibilidad.

El peso puede representar:

- metros recorridos;
- tiempo estimado;
- consumo energético;
- dificultad del terreno;
- riesgo de colisión;
- congestión;
- probabilidad de bloqueo;
- calidad de la comunicación;
- combinación de varios criterios.

Ejemplo:

```text
Pasillo ── 4 m ── Cocina
Pasillo ── 7 m ── Taller
Pasillo ── 5 m ── Almacén
```

Si el objetivo es minimizar distancia, el peso puede ser directamente el número de metros. Si se desea reducir tiempo o riesgo, el peso deberá representar esas magnitudes.

### 4.2.10. Información asociada a las aristas

Una arista puede contener más información que un único peso:

```text
Origen: Pasillo_A
Destino: Pasillo_B
Distancia: 6 m
Tiempo estimado: 12 s
Anchura: 1,4 m
Sentido: bidireccional
Estado: libre
Riesgo: bajo
```

Estos atributos permiten adaptar el grafo a las características reales del robot. Un camino puede ser transitable para un robot pequeño y no serlo para otro más ancho.

### 4.2.11. Grafo no dirigido

Un grafo no dirigido se utiliza cuando una conexión puede recorrerse en ambos sentidos con condiciones equivalentes.

```text
Cocina ───── Pasillo
```

La arista expresa simultáneamente:

```text
Cocina → Pasillo
Pasillo → Cocina
```

Este modelo resulta adecuado para muchos pasillos y puertas convencionales.

### 4.2.12. Grafo dirigido

Un grafo dirigido se utiliza cuando el sentido importa.

Ejemplos:

- una puerta que solamente permite avanzar en una dirección;
- un pasillo de sentido único;
- una rampa que el robot puede bajar pero no subir;
- un ascensor cuya transición depende del estado;
- una zona de trabajo con entrada y salida separadas.

```text
Zona A ─────▶ Zona B
```

En este caso, que exista la transición \(A\rightarrow B\) no implica que exista \(B\rightarrow A\).

También pueden existir dos aristas con costes distintos:

```text
A ── 4 ──▶ B
A ◀── 7 ── B
```

El recorrido inverso puede ser más lento o consumir más energía.

### 4.2.13. Mapa topológico

Un mapa topológico describe lugares y conectividad, pero no necesita reproducir con exactitud la geometría del entorno.

En él interesa saber:

- qué lugares existen;
- qué lugares están conectados;
- qué transiciones son posibles;
- qué coste tiene cada transición.

Ventajas:

- representación compacta;
- interpretación sencilla;
- planificación rápida entre zonas;
- facilidad para incluir información semántica;
- utilidad en edificios, almacenes y entornos estructurados.

Limitación principal: no describe por sí solo la forma exacta de paredes, obstáculos y espacios libres.

### 4.2.14. Mapa métrico

Un mapa métrico conserva información geométrica sobre el entorno. Puede representar coordenadas, distancias, obstáculos y espacio libre.

Ejemplos habituales:

- mapa de ocupación;
- cuadrícula de costes;
- nube de puntos;
- mapa basado en características;
- representación geométrica de paredes y obstáculos.

Un mapa métrico permite calcular movimientos precisos, pero normalmente contiene mucha más información que un mapa topológico.

### 4.2.15. Relación entre mapa métrico y mapa topológico

Ambas representaciones no son excluyentes. Un sistema puede utilizar:

- un mapa topológico para decidir por qué habitaciones o pasillos debe pasar;
- un mapa métrico para desplazarse con precisión dentro de cada zona.

```text
Plan topológico:
Entrada → Pasillo → Almacén → Carga

Plan métrico:
secuencia precisa de posiciones dentro del pasillo y del almacén
```

Esta combinación permite separar una decisión de alto nivel —qué zonas visitar— de una decisión geométrica —cómo atravesarlas sin colisionar—.

### 4.2.16. Una cuadrícula también es un grafo

Un mapa dividido en celdas puede interpretarse como un grafo:

- cada celda libre es un vértice;
- dos celdas vecinas están conectadas por una arista;
- una celda ocupada no se incluye o se marca como bloqueada;
- el coste de una arista representa el coste de pasar de una celda a otra.

En una cuadrícula con conectividad de cuatro vecinos, el robot puede moverse arriba, abajo, izquierda o derecha. Con conectividad de ocho vecinos también puede desplazarse en diagonal.

Esta interpretación permite aplicar algoritmos de grafos, especialmente A*, sobre mapas de ocupación o mapas de costes.

### 4.2.17. Ejemplo conceptual: navegación en una vivienda

Supongamos el siguiente mapa topológico:

```text
Entrada ──4── Pasillo ──3── Cocina
                    │
                    5
                    │
                  Salón ──2── Habitación
                    │
                    4
                    │
                Zona de carga
```

Los vértices representan lugares y los números representan distancias aproximadas.

Si el robot está en la Entrada y debe llegar a la Habitación, una ruta posible es:

```text
Entrada → Pasillo → Salón → Habitación
```

Su coste sería:

\[
4+5+2=11
\]

### 4.2.18. Ejemplo conceptual: navegación en un almacén

En un almacén, los vértices pueden representar:

- zona de recepción;
- cruces de pasillos;
- estanterías;
- estaciones de preparación;
- zona de descarga;
- estaciones de carga de baterías.

Las aristas representan pasillos transitables. Sus pesos pueden combinar distancia, congestión y prioridad.

Un robot que transporta una carga puede necesitar una ruta diferente de un robot vacío si algunos pasillos tienen restricciones de anchura o peso.

### 4.2.19. Vértice de origen y vértice objetivo

Para calcular una ruta deben definirse:

- un vértice de origen \(s\), que representa la posición inicial;
- un vértice objetivo \(t\), que representa el destino.

El problema consiste en encontrar un camino:

\[
P=(v_0,v_1,\dots,v_k)
\]

con:

\[
v_0=s
\]

\[
v_k=t
\]

Cada par consecutivo \((v_i,v_{i+1})\) debe estar conectado por una arista válida.

### 4.2.20. Coste total de una ruta

Si una ruta contiene varias aristas, su coste total es la suma de sus pesos:

\[
C(P)=\sum_{i=0}^{k-1} w(v_i,v_{i+1})
\]

Por ejemplo:

```text
Entrada → Pasillo: 4
Pasillo → Almacén: 5
Almacén → Carga: 3
```

Entonces:

\[
C(P)=4+5+3=12
\]

El algoritmo de caminos mínimos intenta encontrar, entre todas las rutas válidas, la que tenga menor coste total.

### 4.2.21. Dijkstra aplicado a navegación

[Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) encuentra caminos mínimos en grafos con pesos no negativos.

En navegación puede utilizarse cuando:

- se conoce el grafo completo;
- las aristas tienen costes no negativos;
- se desea garantizar el camino de coste mínimo;
- no se dispone de una heurística hacia el objetivo o no se quiere utilizar.

Dijkstra expande progresivamente los vértices de menor distancia acumulada desde el origen. Puede explorar zonas que no apuntan directamente al objetivo, pero garantiza la solución óptima bajo sus condiciones de aplicación.

### 4.2.22. A* aplicado a navegación

[A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) combina:

- el coste acumulado desde el origen;
- una estimación del coste restante hasta el objetivo.

Para cada vértice \(n\), utiliza:

\[
f(n)=g(n)+h(n)
\]

donde:

- \(g(n)\) es el coste conocido desde el origen hasta \(n\);
- \(h(n)\) es la heurística que estima el coste desde \(n\) hasta el objetivo;
- \(f(n)\) es el coste estimado total de una ruta que pasa por \(n\).

La heurística permite orientar la búsqueda hacia el destino y evitar explorar innecesariamente regiones alejadas.

### 4.2.23. Qué es una heurística

Una heurística es una estimación del coste que falta para llegar al objetivo.

En un entorno con coordenadas conocidas pueden utilizarse, por ejemplo:

- distancia euclídea;
- distancia Manhattan;
- distancia diagonal;
- una estimación temporal;
- una estimación energética.

La heurística no representa el coste ya recorrido. Solamente intenta anticipar cuánto podría faltar.

Para que A* mantenga determinadas garantías de optimalidad, la heurística debe elegirse de forma coherente con el coste real del movimiento.

### 4.2.24. Dijkstra frente a A*

| Aspecto | Dijkstra | A* |
|---|---|---|
| Usa coste acumulado | Sí | Sí |
| Usa heurística | No | Sí |
| Se dirige hacia el objetivo | No necesariamente | Sí |
| Garantiza camino mínimo | Sí, con pesos no negativos | Sí, bajo condiciones apropiadas de la heurística |
| Uso típico | Grafos generales y comparación de distancias | Navegación hacia un objetivo concreto |

A* no es automáticamente mejor en todos los casos. Su ventaja depende de que exista una heurística útil y bien elegida.

### 4.2.25. La ruta más corta no siempre es la mejor ruta

La ruta de menor distancia puede atravesar una zona estrecha, congestionada o peligrosa. Por eso, el coste debe reflejar lo que realmente se desea optimizar.

Una función de coste podría combinar varios términos:

\[
w(u,v)=\alpha d(u,v)+\beta t(u,v)+\gamma r(u,v)+\delta e(u,v)
\]

donde:

- \(d\) es distancia;
- \(t\) es tiempo;
- \(r\) es riesgo;
- \(e\) es energía;
- \(\alpha,\beta,\gamma,\delta\) controlan la importancia de cada criterio.

Esto permite que una ruta algo más larga sea preferible si resulta más segura o consume menos energía.

### 4.2.26. Obstáculos y aristas bloqueadas

Si un camino deja de ser transitable, la arista correspondiente puede:

- eliminarse temporalmente;
- marcarse como bloqueada;
- recibir un coste muy alto;
- quedar condicionada al estado de una puerta o mecanismo.

Ejemplo:

```text
Pasillo ──X── Almacén
```

Si esa conexión está bloqueada, cualquier ruta que dependiera de ella deja de ser válida. El planificador debe buscar una alternativa.

### 4.2.27. Actualización dinámica de costes

No siempre es necesario eliminar una arista. También puede actualizarse su coste.

Ejemplos:

- un pasillo con personas recibe mayor coste;
- una zona mojada se considera más arriesgada;
- una puerta abierta reduce el tiempo esperado;
- una ruta congestionada recibe una penalización;
- una zona con mala comunicación se evita si la misión requiere conexión continua.

El grafo puede mantener la misma estructura mientras cambian sus pesos.

### 4.2.28. Replanificación

La replanificación consiste en volver a calcular la ruta cuando cambia la información disponible.

El proceso general es:

1. calcular una ruta inicial;
2. comenzar a seguirla;
3. detectar un cambio en el entorno;
4. modificar aristas o costes;
5. calcular una nueva ruta desde la posición actual;
6. continuar hacia el objetivo.

```text
Ruta inicial:
A → B → C → D

C queda bloqueado:
A → B → E → F → D
```

La nueva ruta no tiene por qué comenzar en el origen original. Debe partir de la posición actual del robot.

### 4.2.29. Obstáculos estáticos y dinámicos

Un obstáculo estático permanece en una posición relativamente estable, como una pared o una estantería fija. Normalmente ya forma parte del mapa.

Un obstáculo dinámico puede aparecer, desaparecer o desplazarse:

- una persona;
- otro robot;
- una carretilla;
- una caja colocada temporalmente;
- una puerta que se abre y se cierra.

Los obstáculos dinámicos suelen requerir actualizaciones frecuentes del mapa local y, cuando afectan a la ruta global, una replanificación.

### 4.2.30. Plan global y plan local

En un sistema robótico resulta útil distinguir dos niveles:

**Plan global**

- conecta la posición actual con el objetivo;
- utiliza una visión amplia del mapa;
- decide por qué zonas debe pasar el robot;
- puede representarse como una ruta dentro de un grafo o una cuadrícula de costes.

**Plan local**

- decide los movimientos inmediatos;
- reacciona a obstáculos cercanos;
- respeta las limitaciones cinemáticas y dinámicas;
- genera órdenes que el controlador puede ejecutar.

El plan global indica **por dónde ir**. El plan local decide **cómo avanzar ahora**.

### 4.2.31. Camino, trayectoria y control

Estos términos no deben confundirse:

- **camino o ruta:** secuencia geométrica o topológica desde origen hasta destino;
- **trayectoria:** camino acompañado de información temporal, velocidades o aceleraciones;
- **control:** órdenes enviadas a los actuadores para seguir la trayectoria.

Un algoritmo de grafos puede devolver una ruta correcta, pero todavía es necesario transformarla en movimientos realizables por el robot.

### 4.2.32. El robot debe saber dónde está

Para seleccionar el vértice de origen o la celda actual, el robot necesita un sistema de localización.

La posición puede obtenerse mediante:

- odometría;
- LiDAR;
- cámaras;
- GNSS en exteriores;
- balizas;
- localización sobre un mapa;
- SLAM.

Si la localización es incorrecta, el planificador puede comenzar desde un lugar equivocado o interpretar mal los obstáculos.

Por tanto, navegación y localización están relacionadas, aunque sean problemas distintos.

### 4.2.33. Conectividad del grafo

Antes de calcular una ruta conviene comprobar si origen y destino pertenecen a la misma componente conexa.

Si no existe ningún camino entre ambos, ningún algoritmo de caminos mínimos podrá inventarlo.

```text
Componente 1: A ─ B ─ C

Componente 2: D ─ E
```

No existe una ruta entre \(A\) y \(E\) mientras no se añada una conexión entre las dos componentes.

### 4.2.34. Zonas inaccesibles y objetivos imposibles

Un objetivo puede ser inalcanzable porque:

- pertenece a otra componente;
- todas sus aristas están bloqueadas;
- el robot no cabe por las conexiones disponibles;
- una restricción de sentido impide llegar;
- el coste máximo permitido se supera;
- la batería disponible no es suficiente.

El sistema debe detectar este caso y comunicar que no existe una ruta válida, en lugar de devolver una ruta incompleta como si fuera correcta.

### 4.2.35. Grafos jerárquicos

En entornos grandes puede utilizarse una jerarquía:

```text
Nivel 1: edificios
Nivel 2: plantas
Nivel 3: habitaciones y pasillos
Nivel 4: posiciones o celdas locales
```

El robot puede calcular primero una ruta de alto nivel y después resolver cada tramo con mayor detalle.

Esta estrategia reduce el tamaño del problema y facilita el razonamiento semántico.

### 4.2.36. Navegación con varios robots

Cuando varios robots comparten el entorno, el grafo puede incluir:

- reservas temporales de aristas;
- zonas ocupadas;
- prioridades;
- sentidos de circulación;
- costes de congestión;
- restricciones para evitar que dos robots entren simultáneamente en un paso estrecho.

En este caso, encontrar individualmente el camino más corto para cada robot no garantiza una solución segura para el conjunto. También es necesario coordinar tiempos y recursos compartidos.

### 4.2.37. Navegación topológica y navegación basada en cuadrículas

| Representación | Vértices | Aristas | Uso principal |
|---|---|---|---|
| Grafo topológico | Lugares significativos | Conexiones entre lugares | Decisiones de alto nivel |
| Cuadrícula | Celdas transitables | Movimientos entre celdas vecinas | Planificación geométrica detallada |
| Grafo jerárquico | Zonas a distintos niveles | Transiciones entre niveles y zonas | Entornos grandes |

Un sistema puede combinar las tres representaciones dependiendo de la escala del problema.

### 4.2.38. Integración con ROS 2 y Nav2

En un sistema basado en ROS 2, la navegación suele organizarse mediante componentes que gestionan:

- mapas;
- transformaciones entre sistemas de referencia;
- localización;
- mapas de costes;
- planificación global;
- planificación local;
- seguimiento del objetivo;
- recuperación ante fallos.

Nav2 proporciona una arquitectura para integrar muchos de estos elementos. Aunque no todos sus componentes utilizan un grafo topológico explícito, la planificación sobre una cuadrícula de costes puede interpretarse como una búsqueda sobre un grafo de celdas conectadas.

También es posible situar un grafo topológico por encima del planificador métrico: primero se eligen las zonas y después se calcula el movimiento preciso entre ellas.

### 4.2.39. Relación con Gazebo

Gazebo permite simular un robot móvil dentro de un entorno con paredes, pasillos, puertas y obstáculos.

Una práctica habitual consiste en:

1. crear el entorno simulado;
2. disponer de un mapa o generarlo;
3. localizar el robot;
4. seleccionar un objetivo;
5. calcular una ruta;
6. ejecutar el movimiento;
7. introducir un obstáculo y observar la replanificación.

La simulación permite comprobar si el modelo del grafo representa correctamente la conectividad real del entorno.

### 4.2.40. Errores comunes

#### Confundir el dibujo con el grafo

La posición visual de los vértices no determina por sí sola la distancia real. El coste está almacenado en las aristas.

#### Conectar lugares que no son realmente transitables

Dos zonas cercanas geométricamente pueden estar separadas por una pared.

#### Usar siempre distancia como coste

La ruta más corta puede no ser la más rápida, segura o eficiente.

#### Ignorar el sentido de las conexiones

Una transición válida en un sentido puede no ser válida en el sentido contrario.

#### No comprobar la conectividad

Si origen y destino están desconectados, no existe solución.

#### Considerar fija una ruta en un entorno dinámico

Cuando cambian obstáculos o costes, la ruta debe validarse o calcularse de nuevo.

#### Confundir plan global con control

La secuencia de vértices no contiene necesariamente las velocidades y giros que debe ejecutar el robot.

### 4.2.41. Criterios para construir un buen grafo de navegación

Un grafo de navegación debería:

- incluir los lugares importantes para la misión;
- evitar vértices redundantes que no aporten decisiones;
- representar correctamente las conexiones transitables;
- conservar el sentido cuando sea relevante;
- utilizar costes coherentes con el objetivo;
- permitir actualizar bloqueos y pesos;
- incluir suficiente información para comprobar restricciones;
- mantener una correspondencia clara con el entorno real.

Un grafo demasiado simple puede omitir restricciones importantes. Uno excesivamente detallado puede aumentar el coste de planificación sin aportar ventajas.

### 4.2.42. Preguntas de comprobación

1. ¿Qué representarían los vértices en un mapa topológico de un almacén?
2. ¿Cuándo debería una conexión ser dirigida?
3. ¿Por qué la distancia no siempre es el mejor peso?
4. ¿Cómo puede representarse un pasillo bloqueado?
5. ¿Qué diferencia existe entre Dijkstra y A*?
6. ¿Por qué una cuadrícula puede considerarse un grafo?
7. ¿Qué diferencia existe entre el plan global y el plan local?
8. ¿Qué ocurre si el origen y el destino pertenecen a componentes distintas?
9. ¿Por qué la localización es necesaria para navegar?
10. ¿Cuándo debe realizarse una replanificación?

### 4.2.43. Ejemplo programado: navegación sobre un mapa de ocupación

El ejemplo práctico del apartado utiliza una cuadrícula de **15 filas por 25 columnas** con aspecto de pequeño almacén. La cuadrícula contiene estanterías, paredes, cajas y pasos alternativos.

La correspondencia con un grafo es directa:

| Elemento de la cuadrícula | Interpretación como grafo |
|---|---|
| Casilla libre | Vértice transitable |
| Casilla negra | Obstáculo; no se crea un vértice disponible |
| Vecindad norte, sur, este u oeste | Arista de coste unitario |
| Casilla inicial | Vértice de origen |
| Casilla objetivo | Vértice de destino |
| Secuencia de casillas | Camino calculado por A* |

No se permiten movimientos diagonales. Por tanto, desde una casilla libre el robot puede intentar desplazarse únicamente en cuatro direcciones:

```text
Norte: (-1, 0)
Sur:   (+1, 0)
Oeste: (0, -1)
Este:  (0, +1)
```

Cada movimiento válido tiene coste 1. La heurística utilizada es la distancia Manhattan:

\[
h(n)=|fila_n-fila_{objetivo}|+|columna_n-columna_{objetivo}|
\]

Esta heurística es adecuada porque coincide con los movimientos permitidos y no presupone desplazamientos diagonales.

La animación utiliza una codificación visual estable:

- **blanco:** casilla libre todavía no descubierta;
- **negro:** obstáculo estático;
- **amarillo:** casilla abierta o situada en la frontera de A*;
- **azul claro:** casilla explorada y cerrada;
- **morado:** casilla que A* está procesando en ese instante;
- **verde azulado:** ruta activa que debe seguir el robot;
- **gris:** ruta anterior que ha dejado de ser válida;
- **naranja:** posición actual del robot;
- **aspa roja:** obstáculo dinámico detectado durante la navegación.

### 4.2.44. Planificación, movimiento y replanificación del ejemplo

La demostración se divide en seis fases:

1. **Mapa:** se crea la cuadrícula y se convierte en un grafo de casillas libres.
2. **A* inicial:** se muestran progresivamente las casillas abiertas, cerradas y la casilla actual.
3. **Movimiento:** el robot recorre una parte de la primera ruta calculada.
4. **Obstáculo:** aparece un nuevo obstáculo en una casilla futura de la ruta.
5. **Replanificación:** se elimina esa casilla del grafo y A* vuelve a ejecutarse desde la posición actual del robot.
6. **Objetivo:** el robot sigue la ruta alternativa y alcanza el destino.

La replanificación no comienza desde el origen inicial. Comienza desde la casilla en la que se encuentra el robot cuando detecta el bloqueo.

Los resultados reproducibles del ejemplo son:

| Magnitud | Resultado |
|---|---:|
| Tamaño de la cuadrícula | 15 × 25 |
| Casillas libres / vértices | 247 |
| Obstáculos estáticos | 128 |
| Aristas de movimiento | 389 |
| Inicio | `(1, 1)` |
| Objetivo | `(13, 23)` |
| Ruta inicial | 34 movimientos |
| Casillas expandidas inicialmente | 169 |
| Posición al detectar el bloqueo | `(2, 9)` |
| Obstáculo dinámico | `(4, 10)` |
| Ruta replanificada desde la posición actual | 27 movimientos |
| Casillas expandidas al replanificar | 147 |
| Coste real total | 36 movimientos |
| Estados de la animación | 254 |

El coste real total es mayor que el coste previsto inicialmente porque el robot ya había recorrido parte de la primera ruta antes de detectar el obstáculo y tuvo que desviarse.

### 4.2.45. Código del apartado

El ejemplo completo se encuentra en el siguiente script del repositorio:

[Ver `02_navegacion_astar_replanificacion.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/02_navegacion_astar_replanificacion.py)

El script realiza cuatro tareas principales:

- crea el mapa de ocupación;
- convierte las casillas transitables en un grafo no dirigido;
- calcula la ruta inicial y la ruta replanificada mediante A*;
- valida e imprime las métricas de la demostración.

A continuación se reproducen las constantes y las funciones del script que construyen el grafo, ejecutan A*, preparan la replanificación y calculan o validan los resultados. No se incluye la llamada a `GraphAnimator`, ya que pertenece únicamente a la representación visual.

```python
FREE = 0
OBSTACLE = 1
MOVEMENTS = (
    (-1, 0),
    (1, 0),
    (0, -1),
    (0, 1),
)


def crear_mapa_ocupacion():
    """
    Crea un mapa de ocupación con aspecto de pequeño almacén.

    Convención:
    - 0: casilla libre y transitable;
    - 1: obstáculo estático.

    Las paredes verticales representan estanterías o divisiones. Sus huecos
    funcionan como pasos entre pasillos y permiten varias rutas alternativas.
    """

    rows = 15
    columns = 25

    occupancy_grid = [
        [FREE for _ in range(columns)]
        for _ in range(rows)
    ]

    # Borde exterior no transitable.
    for row in range(rows):
        occupancy_grid[row][0] = OBSTACLE
        occupancy_grid[row][columns - 1] = OBSTACLE

    for column in range(columns):
        occupancy_grid[0][column] = OBSTACLE
        occupancy_grid[rows - 1][column] = OBSTACLE

    # Estanterías verticales con pasos alternos.
    for row in range(1, 13):
        if row not in {2, 7, 11}:
            occupancy_grid[row][5] = OBSTACLE

    for row in range(2, 14):
        if row not in {4, 9, 12}:
            occupancy_grid[row][10] = OBSTACLE

    for row in range(1, 13):
        if row not in {3, 8, 11}:
            occupancy_grid[row][15] = OBSTACLE

    for row in range(2, 14):
        if row not in {5, 10, 13}:
            occupancy_grid[row][20] = OBSTACLE

    # Obstáculos horizontales cortos que obligan a rodear algunas zonas.
    for column in range(6, 10):
        if column != 8:
            occupancy_grid[5][column] = OBSTACLE

    for column in range(11, 15):
        if column != 13:
            occupancy_grid[10][column] = OBSTACLE

    # Cajas y zonas ocupadas adicionales.
    occupied_cells = {
        (2, 2),
        (2, 3),
        (3, 3),
        (12, 2),
        (11, 3),
        (6, 18),
        (7, 18),
        (8, 18),
        (3, 22),
        (4, 22),
    }

    for row, column in occupied_cells:
        occupancy_grid[row][column] = OBSTACLE

    start = (1, 1)
    goal = (13, 23)

    occupancy_grid[start[0]][start[1]] = FREE
    occupancy_grid[goal[0]][goal[1]] = FREE

    return occupancy_grid, start, goal


def crear_grafo_desde_grid(occupancy_grid):
    """
    Convierte el mapa de ocupación en un grafo no dirigido.

    - Cada casilla libre se convierte en un vértice ``(fila, columna)``.
    - Dos vértices se conectan si sus casillas son adyacentes en vertical u
      horizontal.
    - Cada movimiento tiene coste unitario.
    """

    graph = nx.Graph()
    rows = len(occupancy_grid)
    columns = len(occupancy_grid[0])

    for row in range(rows):
        for column in range(columns):
            if occupancy_grid[row][column] == FREE:
                graph.add_node((row, column))

    for row, column in list(graph.nodes()):
        for row_delta, column_delta in MOVEMENTS:
            neighbor = (
                row + row_delta,
                column + column_delta,
            )

            if neighbor in graph:
                graph.add_edge(
                    (row, column),
                    neighbor,
                    weight=1,
                )

    return graph


def heuristica_manhattan(cell, goal):
    """Calcula la distancia Manhattan entre dos casillas."""

    return (
        abs(cell[0] - goal[0])
        + abs(cell[1] - goal[1])
    )


def reconstruir_camino(predecessors, goal):
    """Reconstruye un camino siguiendo los predecesores de A*."""

    path = [goal]
    current = goal

    while current in predecessors:
        current = predecessors[current]
        path.append(current)

    path.reverse()
    return path


def obtener_vecinos_ordenados(graph, node):
    """
    Devuelve los vecinos en orden estable para que la demo sea reproducible.
    """

    return sorted(graph.neighbors(node))


def calcular_ruta_astar(graph, start, goal):
    """
    Ejecuta A* sin registrar estados.

    Se utiliza para comprobar candidatos a obstáculo dinámico antes de crear
    la secuencia visual definitiva.
    """

    if start not in graph or goal not in graph:
        return None

    priority_queue = []
    insertion_order = 0

    g_scores = {start: 0}
    predecessors = {}
    closed_nodes = set()

    heappush(
        priority_queue,
        (
            heuristica_manhattan(start, goal),
            insertion_order,
            start,
        ),
    )

    while priority_queue:
        f_value, _, current = heappop(priority_queue)

        if current in closed_nodes:
            continue

        expected_f = (
            g_scores[current]
            + heuristica_manhattan(current, goal)
        )

        if f_value != expected_f:
            continue

        if current == goal:
            return reconstruir_camino(predecessors, goal)

        closed_nodes.add(current)

        for neighbor in obtener_vecinos_ordenados(graph, current):
            if neighbor in closed_nodes:
                continue

            candidate_g = g_scores[current] + graph[current][neighbor]["weight"]

            if candidate_g < g_scores.get(neighbor, float("inf")):
                g_scores[neighbor] = candidate_g
                predecessors[neighbor] = current
                insertion_order += 1

                candidate_f = (
                    candidate_g
                    + heuristica_manhattan(neighbor, goal)
                )

                heappush(
                    priority_queue,
                    (
                        candidate_f,
                        insertion_order,
                        neighbor,
                    ),
                )

    return None


def crear_estado_busqueda(
    phase,
    current,
    open_nodes,
    closed_nodes,
    g_scores,
    goal,
    expanded_count,
    message,
):
    """Crea una copia independiente de un estado visual de A*."""

    if current is None:
        current_g = "—"
        current_h = "—"
        current_f = "—"
    else:
        current_g = g_scores.get(current, "—")
        current_h = heuristica_manhattan(current, goal)
        current_f = current_g + current_h

    return {
        "phase": phase,
        "current": current,
        "open_nodes": set(open_nodes),
        "closed_nodes": set(closed_nodes),
        "current_g": current_g,
        "current_h": current_h,
        "current_f": current_f,
        "expanded_count": expanded_count,
        "active_path": [],
        "previous_path": [],
        "traversed_path": [],
        "dynamic_obstacle": None,
        "robot": None,
        "message": message,
    }


def ejecutar_astar_animado(
    graph,
    start,
    goal,
    phase,
    state_stride=2,
):
    """
    Ejecuta A* y registra estados adecuados para la animación.

    Se conserva un estado cada ``state_stride`` expansiones para que la
    animación sea fluida sin generar cientos de imágenes casi idénticas.
    """

    if start not in graph:
        raise ValueError("La casilla inicial no pertenece al grafo.")

    if goal not in graph:
        raise ValueError("La casilla objetivo no pertenece al grafo.")

    priority_queue = []
    insertion_order = 0

    g_scores = {start: 0}
    predecessors = {}
    open_nodes = {start}
    closed_nodes = set()
    states = []
    expanded_count = 0

    heappush(
        priority_queue,
        (
            heuristica_manhattan(start, goal),
            insertion_order,
            start,
        ),
    )

    states.append(
        crear_estado_busqueda(
            phase=phase,
            current=None,
            open_nodes=open_nodes,
            closed_nodes=closed_nodes,
            g_scores=g_scores,
            goal=goal,
            expanded_count=expanded_count,
            message=(
                f"A* comienza en {start}. La prioridad es f(n)=g(n)+h(n)."
            ),
        )
    )

    while priority_queue:
        f_value, _, current = heappop(priority_queue)

        if current in closed_nodes:
            continue

        expected_f = (
            g_scores[current]
            + heuristica_manhattan(current, goal)
        )

        if f_value != expected_f:
            continue

        open_nodes.discard(current)

        if current == goal:
            path = reconstruir_camino(predecessors, goal)

            final_state = crear_estado_busqueda(
                phase=phase,
                current=current,
                open_nodes=open_nodes,
                closed_nodes=closed_nodes,
                g_scores=g_scores,
                goal=goal,
                expanded_count=expanded_count,
                message=(
                    f"A* alcanza el objetivo y reconstruye una ruta de "
                    f"{len(path) - 1} movimientos."
                ),
            )
            final_state["active_path"] = list(path)
            states.append(final_state)

            return {
                "path": path,
                "states": states,
                "expanded_count": expanded_count,
                "closed_nodes": set(closed_nodes),
                "open_nodes": set(open_nodes),
                "g_scores": dict(g_scores),
            }

        closed_nodes.add(current)
        expanded_count += 1

        for neighbor in obtener_vecinos_ordenados(graph, current):
            if neighbor in closed_nodes:
                continue

            edge_cost = graph[current][neighbor].get("weight", 1)
            candidate_g = g_scores[current] + edge_cost

            if candidate_g < g_scores.get(neighbor, float("inf")):
                g_scores[neighbor] = candidate_g
                predecessors[neighbor] = current
                open_nodes.add(neighbor)
                insertion_order += 1

                candidate_f = (
                    candidate_g
                    + heuristica_manhattan(neighbor, goal)
                )

                heappush(
                    priority_queue,
                    (
                        candidate_f,
                        insertion_order,
                        neighbor,
                    ),
                )

        if (
            expanded_count == 1
            or expanded_count % state_stride == 0
        ):
            states.append(
                crear_estado_busqueda(
                    phase=phase,
                    current=current,
                    open_nodes=open_nodes,
                    closed_nodes=closed_nodes,
                    g_scores=g_scores,
                    goal=goal,
                    expanded_count=expanded_count,
                    message=(
                        f"Se expande {current}: g={g_scores[current]}, "
                        f"h={heuristica_manhattan(current, goal)} y "
                        f"f={expected_f}."
                    ),
                )
            )

    raise nx.NetworkXNoPath(
        f"No existe una ruta entre {start} y {goal}."
    )


def seleccionar_obstaculo_dinamico(
    graph,
    initial_path,
    travelled_steps,
    goal,
):
    """
    Selecciona una casilla futura de la ruta cuya ocupación obligue a desviar
    al robot, pero sin dejar el objetivo inaccesible.
    """

    robot_position = initial_path[travelled_steps]
    initial_cost = len(initial_path) - 1

    candidate_cells = initial_path[
        travelled_steps + 3:
        -3
    ]

    for candidate in candidate_cells:
        blocked_graph = graph.copy()
        blocked_graph.remove_node(candidate)

        alternative_path = calcular_ruta_astar(
            blocked_graph,
            robot_position,
            goal,
        )

        if alternative_path is None:
            continue

        total_cost = travelled_steps + len(alternative_path) - 1

        if total_cost > initial_cost:
            return candidate, robot_position

    raise RuntimeError(
        "No se encontró un obstáculo dinámico que produjera una "
        "replanificación válida."
    )


def copiar_estado(state):
    """Copia las estructuras mutables de un estado de animación."""

    copied = dict(state)

    for key in (
        "open_nodes",
        "closed_nodes",
    ):
        copied[key] = set(state.get(key, set()))

    for key in (
        "active_path",
        "previous_path",
        "traversed_path",
    ):
        copied[key] = list(state.get(key, []))

    return copied


def repetir_estado(states, state, repetitions):
    """Añade varias copias de un estado para crear una pausa visual."""

    for _ in range(repetitions):
        states.append(copiar_estado(state))


def completar_metricas_estado(
    state,
    graph,
    initial_path,
    replanned_path,
    travelled_cost,
    total_travel_cost,
):
    """Añade métricas comunes a un estado ya construido."""

    state["graph_nodes"] = graph.number_of_nodes()
    state["graph_edges"] = graph.number_of_edges()
    state["initial_path_cost"] = len(initial_path) - 1
    state["replanned_path_cost"] = len(replanned_path) - 1
    state["travelled_cost"] = travelled_cost
    state["total_travel_cost"] = total_travel_cost

    return state


def crear_estados_navegacion(
    graph,
    start,
    goal,
    travelled_steps=9,
):
    """
    Construye toda la demostración:

    1. planificación inicial;
    2. movimiento parcial;
    3. aparición de un obstáculo;
    4. replanificación;
    5. llegada al objetivo.
    """

    initial_result = ejecutar_astar_animado(
        graph=graph,
        start=start,
        goal=goal,
        phase="initial_search",
        state_stride=2,
    )
    initial_path = initial_result["path"]

    dynamic_obstacle, robot_position = seleccionar_obstaculo_dinamico(
        graph=graph,
        initial_path=initial_path,
        travelled_steps=travelled_steps,
        goal=goal,
    )

    replanning_graph = graph.copy()
    replanning_graph.remove_node(dynamic_obstacle)

    replanning_result = ejecutar_astar_animado(
        graph=replanning_graph,
        start=robot_position,
        goal=goal,
        phase="replanning",
        state_stride=2,
    )
    replanned_path = replanning_result["path"]

    total_travel_cost = (
        travelled_steps
        + len(replanned_path)
        - 1
    )

    states = []

    map_state = {
        "phase": "map",
        "current": None,
        "open_nodes": set(),
        "closed_nodes": set(),
        "current_g": "—",
        "current_h": "—",
        "current_f": "—",
        "expanded_count": 0,
        "active_path": [],
        "previous_path": [],
        "traversed_path": [],
        "dynamic_obstacle": None,
        "robot": start,
        "message": (
            "El mapa de ocupación se convierte en un grafo de casillas "
            "libres conectadas en cuatro direcciones."
        ),
    }
    completar_metricas_estado(
        map_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=0,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, map_state, 8)

    for state in initial_result["states"]:
        state["robot"] = start
        completar_metricas_estado(
            state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=0,
            total_travel_cost=total_travel_cost,
        )
        states.append(state)

    initial_path_state = copiar_estado(initial_result["states"][-1])
    initial_path_state["phase"] = "initial_path"
    initial_path_state["current"] = None
    initial_path_state["current_g"] = "—"
    initial_path_state["current_h"] = "—"
    initial_path_state["current_f"] = "—"
    initial_path_state["active_path"] = list(initial_path)
    initial_path_state["robot"] = start
    initial_path_state["message"] = (
        f"Ruta inicial encontrada: {len(initial_path) - 1} movimientos. "
        "El robot comienza a seguirla."
    )
    completar_metricas_estado(
        initial_path_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=0,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, initial_path_state, 8)

    for step in range(1, travelled_steps + 1):
        movement_state = copiar_estado(initial_path_state)
        movement_state["phase"] = "movement"
        movement_state["robot"] = initial_path[step]
        movement_state["traversed_path"] = initial_path[: step + 1]
        movement_state["message"] = (
            f"El robot avanza por la ruta inicial: paso "
            f"{step} de {travelled_steps}."
        )
        completar_metricas_estado(
            movement_state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=step,
            total_travel_cost=total_travel_cost,
        )
        repetir_estado(states, movement_state, 2)

    obstacle_state = copiar_estado(states[-1])
    obstacle_state["phase"] = "obstacle"
    obstacle_state["dynamic_obstacle"] = dynamic_obstacle
    obstacle_state["previous_path"] = list(initial_path)
    obstacle_state["active_path"] = []
    obstacle_state["message"] = (
        f"Los sensores detectan un obstáculo nuevo en {dynamic_obstacle}. "
        "La ruta inicial deja de ser válida."
    )
    completar_metricas_estado(
        obstacle_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=travelled_steps,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, obstacle_state, 10)

    traversed_before_replanning = initial_path[: travelled_steps + 1]

    for state in replanning_result["states"]:
        state["phase"] = "replanning"
        state["robot"] = robot_position
        state["dynamic_obstacle"] = dynamic_obstacle
        state["previous_path"] = list(initial_path)
        state["traversed_path"] = list(traversed_before_replanning)
        state["message"] = (
            "A* vuelve a ejecutarse desde la posición actual del robot. "
            + state["message"]
        )
        completar_metricas_estado(
            state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=travelled_steps,
            total_travel_cost=total_travel_cost,
        )
        states.append(state)

    replanned_state = copiar_estado(replanning_result["states"][-1])
    replanned_state["phase"] = "replanned_path"
    replanned_state["current"] = None
    replanned_state["current_g"] = "—"
    replanned_state["current_h"] = "—"
    replanned_state["current_f"] = "—"
    replanned_state["robot"] = robot_position
    replanned_state["dynamic_obstacle"] = dynamic_obstacle
    replanned_state["previous_path"] = list(initial_path)
    replanned_state["active_path"] = list(replanned_path)
    replanned_state["traversed_path"] = list(traversed_before_replanning)
    replanned_state["message"] = (
        f"Ruta alternativa encontrada: {len(replanned_path) - 1} "
        "movimientos desde la posición actual."
    )
    completar_metricas_estado(
        replanned_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=travelled_steps,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, replanned_state, 10)

    for step in range(1, len(replanned_path)):
        final_movement_state = copiar_estado(replanned_state)
        final_movement_state["phase"] = "final_movement"
        final_movement_state["robot"] = replanned_path[step]
        final_movement_state["traversed_path"] = (
            list(traversed_before_replanning)
            + replanned_path[1: step + 1]
        )
        final_movement_state["message"] = (
            f"El robot sigue la ruta replanificada: "
            f"{step} de {len(replanned_path) - 1} movimientos."
        )
        completar_metricas_estado(
            final_movement_state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=travelled_steps + step,
            total_travel_cost=total_travel_cost,
        )
        states.append(final_movement_state)

    finished_state = copiar_estado(states[-1])
    finished_state["phase"] = "finished"
    finished_state["robot"] = goal
    finished_state["message"] = (
        f"Objetivo alcanzado. Coste inicial previsto: "
        f"{len(initial_path) - 1}; coste real tras replanificar: "
        f"{total_travel_cost}."
    )
    completar_metricas_estado(
        finished_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=total_travel_cost,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, finished_state, 10)

    return {
        "states": states,
        "initial_path": initial_path,
        "replanned_path": replanned_path,
        "dynamic_obstacle": dynamic_obstacle,
        "robot_position_when_blocked": robot_position,
        "travelled_steps": travelled_steps,
        "total_travel_cost": total_travel_cost,
        "initial_expanded": initial_result["expanded_count"],
        "replanned_expanded": replanning_result["expanded_count"],
    }


def validar_camino(graph, path):
    """Comprueba que un camino esté formado por aristas válidas."""

    if not path:
        raise ValueError("El camino no puede estar vacío.")

    for origin, destination in zip(path[:-1], path[1:]):
        if not graph.has_edge(origin, destination):
            raise ValueError(
                f"El movimiento {origin}→{destination} no es válido."
            )


def validar_demostracion(
    occupancy_grid,
    graph,
    start,
    goal,
    result,
):
    """Valida las propiedades esenciales de la demostración."""

    if occupancy_grid[start[0]][start[1]] != FREE:
        raise ValueError("La casilla inicial debe ser transitable.")

    if occupancy_grid[goal[0]][goal[1]] != FREE:
        raise ValueError("La casilla objetivo debe ser transitable.")

    if not nx.is_connected(graph):
        raise ValueError("El grafo de casillas libres debe ser conexo.")

    initial_path = result["initial_path"]
    replanned_path = result["replanned_path"]
    dynamic_obstacle = result["dynamic_obstacle"]
    robot_position = result["robot_position_when_blocked"]

    validar_camino(graph, initial_path)

    if initial_path[0] != start or initial_path[-1] != goal:
        raise ValueError("La ruta inicial no conecta inicio y objetivo.")

    if dynamic_obstacle not in initial_path:
        raise ValueError(
            "El obstáculo dinámico debe bloquear la ruta inicial."
        )

    if replanned_path[0] != robot_position:
        raise ValueError(
            "La ruta replanificada debe comenzar en la posición actual."
        )

    if replanned_path[-1] != goal:
        raise ValueError(
            "La ruta replanificada debe terminar en el objetivo."
        )

    if dynamic_obstacle in replanned_path:
        raise ValueError(
            "La ruta replanificada no puede atravesar el obstáculo."
        )

    replanning_graph = graph.copy()
    replanning_graph.remove_node(dynamic_obstacle)
    validar_camino(replanning_graph, replanned_path)


def imprimir_resumen(graph, result, start, goal):
    """Imprime los resultados principales de la demostración."""

    initial_cost = len(result["initial_path"]) - 1
    replanned_cost = len(result["replanned_path"]) - 1

    print("\n=== Navegación en grid con A* y replanificación ===")
    print(f"Inicio: {start}")
    print(f"Objetivo: {goal}")
    print(f"Vértices transitables: {graph.number_of_nodes()}")
    print(f"Aristas de movimiento: {graph.number_of_edges()}")
    print(f"Ruta inicial: {initial_cost} movimientos")
    print(f"Casillas expandidas inicialmente: {result['initial_expanded']}")
    print(
        "Posición del robot al detectar el obstáculo: "
        f"{result['robot_position_when_blocked']}"
    )
    print(f"Obstáculo dinámico: {result['dynamic_obstacle']}")
    print(
        "Ruta replanificada desde la posición actual: "
        f"{replanned_cost} movimientos"
    )
    print(f"Casillas expandidas al replanificar: {result['replanned_expanded']}")
    print(f"Coste real total: {result['total_travel_cost']} movimientos")
    print(f"Estados de animación: {len(result['states'])}")
```

La función `crear_grafo_desde_grid()` materializa la relación entre cuadrícula y grafo: cada casilla libre se convierte en un vértice y cada movimiento ortogonal posible se convierte en una arista de peso 1.

A* utiliza:

\[
f(n)=g(n)+h(n)
\]

- `g(n)` es el número de movimientos acumulados desde la casilla inicial;
- `h(n)` es la distancia Manhattan hasta el objetivo;
- `f(n)` es la prioridad utilizada para escoger la siguiente casilla.

La función `seleccionar_obstaculo_dinamico()` busca una casilla futura de la ruta inicial que obligue a desviarse, pero comprueba antes que todavía exista una ruta alternativa hasta el objetivo. De esta forma, la demostración siempre muestra una replanificación válida y reproducible.

### 4.2.46. Resultado visual

![Navegación robótica con A* y replanificación dinámica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/02_navegacion_astar_replanificacion.png)

La imagen muestra el estado final de la navegación. Las casillas negras representan obstáculos y las blancas las posiciones transitables que no fue necesario explorar. Las casillas amarillas y azules permiten observar la frontera y la región examinada por A*. La ruta inicial aparece atenuada en gris, mientras que la ruta replanificada se muestra en verde azulado. El aspa roja señala el obstáculo dinámico y el marcador naranja indica que el robot ha alcanzado el objetivo.

El panel lateral resume la transformación del mapa en un grafo y presenta el número de vértices, aristas, casillas abiertas y cerradas. En la parte inferior se conservan las seis fases de la demostración y la comparación entre el coste inicialmente previsto y el coste real después de replanificar.

### 4.2.47. Vídeo o demostración visual

[02_navegacion_astar_replanificacion.webm](https://github.com/user-attachments/assets/2fc1b928-a2a7-4cd9-8af2-2cc8053fa208)

El vídeo debe mostrar la animación completa desde la construcción del mapa hasta la llegada al objetivo. Primero se observa cómo A* expande las casillas y reconstruye la ruta inicial. Después, el robot avanza, aparece un obstáculo sobre el camino y la ruta anterior deja de ser válida. Finalmente, A* vuelve a ejecutarse desde la posición actual, calcula una alternativa y el robot continúa hasta el destino.

El vídeo permite apreciar con claridad que el mapa de ocupación se trata internamente como un grafo dinámico: cuando una casilla deja de ser transitable, se elimina el vértice correspondiente y se calculan nuevas conexiones y una nueva ruta.

### 4.2.48. Resumen rápido

- Los vértices representan lugares, zonas, posiciones o celdas.
- Las aristas representan desplazamientos válidos.
- Los pesos expresan distancia, tiempo, energía, riesgo u otros costes.
- Los grafos pueden ser dirigidos o no dirigidos.
- Un mapa topológico describe conectividad; un mapa métrico describe geometría.
- Una cuadrícula puede interpretarse como un grafo de celdas conectadas.
- Dijkstra calcula caminos mínimos usando costes acumulados.
- A* añade una heurística para orientar la búsqueda hacia el objetivo.
- Los obstáculos pueden bloquear aristas o aumentar sus costes.
- La replanificación actualiza la ruta cuando cambia el entorno.
- La ruta global todavía debe convertirse en movimientos controlables por el robot.

### 4.2.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las casillas transitables como vértices y los movimientos permitidos como aristas |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta la existencia de rutas, la conectividad del mapa y los caminos alternativos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar las celdas libres, sus vecinos y los costes de movimiento |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Puede calcular rutas con el menor número de movimientos cuando todas las aristas tienen el mismo coste |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Calcula rutas de coste mínimo cuando las aristas representan distancia, tiempo, energía o riesgo |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Es el algoritmo utilizado en el ejemplo para orientar la búsqueda mediante la distancia Manhattan |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#41-por-qué-los-grafos-son-importantes-en-robótica) | Introduce la navegación como uno de los principales usos de los grafos en un robot |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Continúa desde la ruta discreta hasta configuraciones, transiciones válidas y trayectorias sin colisiones |
| [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos) | Explica cómo los sensores permiten identificar obstáculos y actualizar la representación utilizada para navegar |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Relaciona la navegación con la necesidad de localizar al robot y construir o actualizar el mapa |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Permite distinguir el grafo utilizado para estimar poses del grafo utilizado para buscar una ruta |

---

### 4.2.50. Siguiente lectura recomendada

Después de estudiar cómo convertir un mapa de ocupación en un grafo, calcular una ruta mediante A* y replanificar cuando aparece un obstáculo, las siguientes lecturas recomendadas son:

1. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para pasar de una ruta formada por celdas a un problema más general de estados, configuraciones y movimientos válidos sin colisión.

2. [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)  
   Para estudiar cómo el robot obtiene información del entorno y detecta los obstáculos que modifican el mapa de navegación.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam)  
   Para comprender cómo un robot puede localizarse y construir un mapa cuando no dispone de una representación completa del entorno.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam)  
   Para estudiar cómo las poses y las mediciones forman un grafo de optimización diferente del grafo discreto utilizado por el planificador.

> **Idea de continuidad:**  
> Este apartado ha calculado una ruta sobre una representación discreta del entorno. El siguiente paso es estudiar cómo convertir esa ruta en una secuencia de movimientos que respete la geometría, las colisiones y las restricciones reales del robot.

---

<a id="continuacion-en-grafos-3"></a>

## ➡️ Continuación de la hoja

### [Grafos (3) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **4.3–4.5. Grafos aplicados a robótica.**
- **5.1–5.4. Matemáticas para optimización en grafos.**

### [Grafos (4) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **5.5–5.7. Matemáticas para optimización en grafos.**
- **6.1–6.2. Introducción a SLAM y Pose Graph SLAM.**

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **6.3–6.6. Loop closure, landmarks, error pose-landmark y asociación de datos.**

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **6.7–6.8. Funciones robustas y SLAM multi-robot.**
- **7. Herramientas, ejercicios y proyecto final.**
- **8. Resumen, códigos y conexiones.**

> **Siguiente lectura recomendada:**  
> [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)

---

[⬅️ Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

---

<a id="4-3-grafos-para-planificacion-de-movimiento"></a>

## 4.3. Grafos para planificación de movimiento

La **planificación de movimiento** estudia cómo encontrar una secuencia de movimientos que lleve a un robot desde una configuración inicial hasta una configuración objetivo sin atravesar obstáculos y respetando sus restricciones geométricas y cinemáticas.

En este contexto, un grafo no representa necesariamente habitaciones o zonas completas. Sus vértices pueden representar **configuraciones válidas del robot**, mientras que sus aristas representan **movimientos locales que pueden ejecutarse sin colisión**.

```mermaid
flowchart LR
    A["4.3. Grafos para planificación de movimiento"]
    B["Espacio de configuraciones"]
    C["Colisiones y movimientos válidos"]
    D["PRM y métodos de muestreo"]
    E["Robots móviles y manipuladores"]
    F["Trayectorias y ejecución"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#436-el-espacio-de-configuraciones"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4311-cuándo-existe-una-arista"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4316-probabilistic-roadmap-prm"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4328-planificación-para-un-robot-móvil"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4336-camino-trayectoria-y-control"
```

### 4.3.1. Idea central

Un robot no puede desplazarse directamente entre dos estados cualesquiera. El movimiento debe ser compatible con:

- la forma y el tamaño del robot;
- la posición de los obstáculos;
- los límites de sus articulaciones;
- las direcciones en las que puede moverse;
- la velocidad y la aceleración permitidas;
- la necesidad de evitar colisiones durante toda la transición.

La idea fundamental consiste en construir un grafo:

\[
G=(V,E)
\]

donde:

- cada vértice \(v\in V\) representa una configuración válida del robot;
- cada arista \((u,v)\in E\) representa un movimiento local válido entre dos configuraciones;
- un camino dentro del grafo representa una posible solución al problema de movimiento.

### 4.3.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir entre posición, pose y configuración;
2. comprender qué es el espacio de configuraciones;
3. representar configuraciones válidas mediante vértices;
4. decidir cuándo dos configuraciones pueden conectarse mediante una arista;
5. entender el papel de la comprobación de colisiones;
6. interpretar el funcionamiento general de PRM;
7. relacionar la planificación de un robot móvil con la de un manipulador;
8. distinguir entre camino geométrico, trayectoria temporal y control;
9. comprender la conexión con Gazebo, MoveIt, Nav2 y la cinemática robótica.

### 4.3.3. Navegación y planificación de movimiento no son exactamente lo mismo

En el apartado anterior se estudió la navegación sobre un mapa de ocupación. Allí, una casilla libre podía convertirse en un vértice y A* buscaba una ruta entre dos casillas.

La planificación de movimiento es más general. No solo pregunta por qué lugares debe pasar el robot, sino también:

- qué configuración exacta debe adoptar;
- si su volumen cabe entre los obstáculos;
- si puede girar o cambiar de orientación;
- si sus articulaciones pueden realizar la transición;
- si el movimiento intermedio permanece libre de colisiones.

Por tanto:

| Navegación | Planificación de movimiento |
|---|---|
| Se centra en llegar a una zona o posición | Se centra en encontrar configuraciones y movimientos ejecutables |
| Puede usar celdas o lugares como vértices | Usa configuraciones completas como vértices |
| Suele trabajar en el espacio físico | Trabaja frecuentemente en el espacio de configuraciones |
| Produce una ruta global | Produce un camino geométrico que después debe convertirse en trayectoria |

### 4.3.4. Posición, pose y configuración

Estos conceptos están relacionados, pero no son equivalentes.

#### Posición

Describe dónde se encuentra un punto del robot. En dos dimensiones puede escribirse como:

\[
p=(x,y)
\]

#### Pose

Incluye la posición y la orientación. Para un robot móvil planar:

\[
q=(x,y,\theta)
\]

#### Configuración

Es el conjunto mínimo de variables necesarias para describir completamente el estado geométrico del robot.

Para un brazo de dos articulaciones rotacionales:

\[
q=(q_1,q_2)
\]

Una configuración no tiene por qué coincidir con una posición cartesiana. En un manipulador, representa normalmente los valores de sus articulaciones.

### 4.3.5. Formulación del problema

Un problema básico de planificación de movimiento contiene:

- una configuración inicial \(q_{inicio}\);
- una configuración objetivo \(q_{objetivo}\);
- una descripción del robot;
- una descripción de los obstáculos;
- un conjunto de restricciones;
- un criterio para comparar soluciones.

Se busca un camino continuo:

\[
\sigma:[0,1]\rightarrow \mathcal{C}_{libre}
\]

que cumpla:

\[
\sigma(0)=q_{inicio}
\]

\[
\sigma(1)=q_{objetivo}
\]

Además, todas las configuraciones recorridas deben permanecer libres de colisión.

### 4.3.6. El espacio de configuraciones

El **espacio de configuraciones**, representado por \(\mathcal{C}\), contiene todas las configuraciones que el robot puede adoptar.

Ejemplos:

- robot puntual en 2D: \(\mathcal{C}=\mathbb{R}^2\);
- robot móvil con orientación: \(\mathcal{C}=\mathbb{R}^2\times S^1\);
- brazo planar de dos articulaciones: \(\mathcal{C}=S^1\times S^1\), considerando articulaciones rotacionales completas;
- manipulador de \(n\) articulaciones: cada configuración puede escribirse como \(q=(q_1,\ldots,q_n)\).

Cada punto de \(\mathcal{C}\) representa una configuración completa del robot.

### 4.3.7. Configuraciones libres y configuraciones en colisión

El espacio de configuraciones se divide en dos regiones:

\[
\mathcal{C}=\mathcal{C}_{libre}\cup\mathcal{C}_{obs}
\]

- \(\mathcal{C}_{libre}\): configuraciones en las que el robot no colisiona;
- \(\mathcal{C}_{obs}\): configuraciones en las que alguna parte del robot intersecta un obstáculo.

El planificador debe construir un camino contenido completamente en \(\mathcal{C}_{libre}\).

No basta con comprobar que la configuración inicial y la final sean válidas. Todas las configuraciones intermedias del movimiento deben serlo también.

### 4.3.8. Por qué transformar el problema al espacio de configuraciones

En el espacio físico puede resultar difícil razonar simultáneamente sobre:

- la posición del robot;
- su orientación;
- su tamaño;
- la posición de cada articulación;
- las colisiones de todas sus partes.

El espacio de configuraciones transforma el problema en otro más abstracto:

> mover un punto, que representa la configuración completa del robot, desde \(q_{inicio}\) hasta \(q_{objetivo}\) evitando la región \(\mathcal{C}_{obs}\).

Esta transformación no elimina la dificultad, pero permite formular el problema de manera matemática y aplicar algoritmos de búsqueda sobre grafos.

### 4.3.9. Robot puntual y robot con volumen

Un robot puntual puede considerarse libre siempre que su posición no coincida con un obstáculo.

Sin embargo, un robot real tiene anchura, longitud y forma. Aunque su centro no esté dentro de un obstáculo, una parte de su cuerpo podría colisionar.

Una técnica habitual consiste en ampliar los obstáculos según el radio o la geometría del robot. Después, el robot puede tratarse aproximadamente como un punto que se mueve entre los obstáculos ampliados.

Esta operación introduce un **margen de seguridad** y simplifica la comprobación geométrica.

### 4.3.10. Qué representa un vértice

En un grafo de planificación de movimiento, un vértice puede representar:

- una posición \((x,y)\) de un robot puntual;
- una pose \((x,y,\theta)\) de un robot móvil;
- una configuración articular \((q_1,q_2)\);
- una configuración de un manipulador de más grados de libertad;
- una muestra aleatoria de \(\mathcal{C}_{libre}\);
- una configuración inicial u objetivo añadida expresamente al grafo.

El significado debe indicarse siempre de forma explícita. Dos grafos pueden tener la misma estructura y representar robots completamente diferentes.

### 4.3.11. Cuándo existe una arista

Dos vértices se conectan cuando existe un movimiento local válido entre sus configuraciones.

Para añadir la arista \((q_i,q_j)\), normalmente se comprueba que:

1. ambas configuraciones pertenecen a \(\mathcal{C}_{libre}\);
2. el robot puede interpolar o desplazarse entre ellas;
3. el movimiento no atraviesa obstáculos;
4. se respetan los límites articulares;
5. se cumplen las restricciones cinemáticas consideradas por el modelo.

Una arista no significa simplemente que dos configuraciones estén cerca. Significa que el planificador local ha aceptado la transición.

### 4.3.12. El planificador local

El **planificador local** intenta conectar dos configuraciones cercanas mediante un movimiento sencillo.

Algunos ejemplos son:

- segmento recto entre dos posiciones 2D;
- interpolación lineal de las articulaciones;
- arco compatible con el giro de un vehículo;
- integración breve de un modelo cinemático;
- movimiento cartesiano restringido del efector final.

El planificador local responde a una pregunta concreta:

> ¿puede el robot pasar directamente de \(q_i\) a \(q_j\) sin colisionar y respetando las restricciones consideradas?

### 4.3.13. Comprobación de colisiones de una arista

Para validar una arista no basta con comprobar sus extremos. La transición debe muestrearse en varios puntos intermedios.

Si se interpola entre \(q_i\) y \(q_j\), pueden comprobarse configuraciones de la forma:

\[
q(\alpha)=(1-\alpha)q_i+\alpha q_j,
\qquad 0\leq \alpha\leq 1
\]

Para cada valor de \(\alpha\), se verifica si el robot colisiona.

Una resolución demasiado baja puede omitir una colisión estrecha. Una resolución excesivamente alta aumenta el coste computacional.

### 4.3.14. Pesos y costes de las aristas

Las aristas pueden tener un peso que represente:

- distancia recorrida;
- cambio articular;
- tiempo estimado;
- consumo energético;
- proximidad a obstáculos;
- dificultad del movimiento;
- suavidad;
- riesgo;
- combinación ponderada de varios criterios.

Para dos posiciones 2D puede utilizarse la distancia euclídea:

\[
w(q_i,q_j)=\sqrt{(x_j-x_i)^2+(y_j-y_i)^2}
\]

Para configuraciones articulares puede emplearse una norma:

\[
w(q_i,q_j)=\lVert q_j-q_i\rVert
\]

El camino final puede calcularse con Dijkstra o A* sobre el roadmap construido.

### 4.3.15. Discretización y muestreo

Existen dos estrategias generales para obtener vértices:

#### Discretización regular

Se divide el espacio en celdas o valores uniformes. Es sencilla, pero el número de estados puede crecer rápidamente al aumentar las dimensiones.

#### Muestreo

Se selecciona un conjunto de configuraciones representativas de \(\mathcal{C}_{libre}\). Después se intenta conectarlas.

El muestreo es especialmente importante cuando el espacio de configuraciones tiene muchas dimensiones y una cuadrícula completa sería demasiado grande.

### 4.3.16. Probabilistic Roadmap: PRM

**PRM**, o *Probabilistic Roadmap*, es un método de planificación basado en muestreo.

Su objetivo es construir un grafo llamado **roadmap**:

- los vértices son configuraciones libres muestreadas;
- las aristas son conexiones locales válidas;
- una búsqueda posterior encuentra un camino dentro del roadmap.

PRM resulta especialmente útil cuando se desea reutilizar el mismo entorno para resolver varias consultas con diferentes configuraciones iniciales y finales.

### 4.3.17. Fases principales de PRM

PRM puede separarse en dos fases.

#### Fase de construcción

1. se generan configuraciones candidatas;
2. se descartan las que están en colisión;
3. se buscan vecinos cercanos;
4. se intentan conexiones mediante un planificador local;
5. se añaden las aristas válidas al roadmap.

#### Fase de consulta

1. se incorporan \(q_{inicio}\) y \(q_{objetivo}\);
2. se conectan con configuraciones cercanas;
3. se ejecuta un algoritmo de caminos mínimos;
4. se reconstruye el camino;
5. opcionalmente se suaviza la solución.

### 4.3.18. Muestreo de configuraciones

El muestreo puede realizarse de distintas maneras:

- aleatorio uniforme;
- mediante una rejilla;
- con secuencias de baja discrepancia;
- aumentando la densidad cerca de obstáculos;
- favoreciendo pasos estrechos;
- combinando muestras aleatorias y deterministas.

En un ejemplo didáctico conviene utilizar una semilla fija para que el roadmap sea reproducible.

### 4.3.19. Descartar muestras en colisión

Cada configuración candidata debe comprobarse antes de entrar en el grafo.

Para un robot puntual en 2D, la comprobación puede consistir en verificar si el punto cae dentro de un obstáculo.

Para un robot con volumen o un manipulador, deben comprobarse las intersecciones entre:

- el cuerpo del robot y los obstáculos;
- cada eslabón y los obstáculos;
- partes diferentes del propio robot, cuando se considere la autocolisión.

Solo las configuraciones válidas pasan a formar parte del roadmap.

### 4.3.20. Selección de vecinos

Una vez aceptada una muestra, PRM intenta conectarla con otras configuraciones cercanas.

Dos criterios frecuentes son:

- conectar con los \(k\) vecinos más próximos;
- conectar con todos los vecinos situados dentro de un radio \(r\).

Un valor demasiado pequeño puede producir un grafo desconectado. Un valor demasiado grande genera muchas comprobaciones de colisión y aristas innecesarias.

### 4.3.21. Validación de las conexiones

Para cada pareja candidata se aplica el planificador local.

Si el segmento o la interpolación atraviesa un obstáculo:

```text
muestra A ───── obstáculo ───── muestra B
```

no se añade la arista.

Si toda la transición es válida:

```text
muestra A ───────────────────── muestra B
```

la arista se incorpora con su peso correspondiente.

Esta etapa transforma una nube de puntos libres en un grafo utilizable.

### 4.3.22. Búsqueda del camino sobre el roadmap

Una vez construido el roadmap, el problema vuelve a ser una búsqueda sobre grafos.

Puede utilizarse:

- BFS, si todas las aristas tienen el mismo coste;
- Dijkstra, si los costes son no negativos;
- A*, si existe una heurística adecuada;
- otros métodos según las restricciones del problema.

La salida es una secuencia:

\[
q_{inicio},q_1,q_2,\ldots,q_k,q_{objetivo}
\]

Cada pareja consecutiva está conectada por una arista validada.

### 4.3.23. Completitud probabilística

PRM no garantiza encontrar una solución con un número finito concreto de muestras, aunque exista un camino.

Sin embargo, bajo condiciones adecuadas, al aumentar el número de muestras aumenta la probabilidad de capturar la conectividad de \(\mathcal{C}_{libre}\). Esta propiedad se denomina **completitud probabilística**.

En términos prácticos:

- pocas muestras pueden no descubrir un paso válido;
- más muestras suelen mejorar la conectividad;
- el coste de construcción también aumenta.

### 4.3.24. Pasos estrechos

Los pasos estrechos constituyen una dificultad importante para los métodos de muestreo.

Si una región libre ocupa muy poco volumen dentro de \(\mathcal{C}\), es poco probable que un muestreo uniforme coloque suficientes vértices en ella.

Posibles estrategias:

- aumentar el número de muestras;
- muestrear cerca de los límites de los obstáculos;
- introducir puntos deterministas en zonas críticas;
- adaptar el radio de conexión;
- utilizar técnicas específicas para pasos estrechos.

### 4.3.25. Número de muestras y densidad del roadmap

Existe un compromiso entre calidad y coste computacional.

| Roadmap poco denso | Roadmap muy denso |
|---|---|
| Menos vértices y aristas | Más vértices y aristas |
| Construcción rápida | Más comprobaciones de colisión |
| Puede quedar desconectado | Mayor probabilidad de encontrar rutas |
| Caminos posiblemente pobres | Caminos generalmente más flexibles |

No existe un único número correcto de muestras para todos los problemas.

### 4.3.26. Suavizado del camino

El camino obtenido sobre el roadmap puede contener giros innecesarios porque debe pasar por los vértices muestreados.

Una técnica sencilla de suavizado consiste en:

1. seleccionar dos configuraciones no consecutivas del camino;
2. comprobar si pueden conectarse directamente;
3. sustituir el tramo intermedio si la conexión es válida;
4. repetir el proceso varias veces.

El suavizado reduce la longitud y el número de cambios de dirección, pero cada atajo debe volver a comprobarse contra colisiones.

### 4.3.27. Reutilización del roadmap

Una ventaja característica de PRM es que la fase costosa de construcción puede reutilizarse.

Si el entorno no cambia, el mismo roadmap puede servir para distintas consultas:

```text
consulta 1: qA → qB
consulta 2: qC → qD
consulta 3: qE → qF
```

En cada consulta solo es necesario conectar el nuevo origen y el nuevo objetivo con el grafo y ejecutar la búsqueda.

Esta propiedad resulta útil en entornos conocidos donde el robot realiza muchas tareas.

### 4.3.28. Planificación para un robot móvil

Para un robot puntual en 2D, cada configuración puede ser:

\[
q=(x,y)
\]

Si también importa la orientación:

\[
q=(x,y,\theta)
\]

Dos posiciones cercanas pueden ser fáciles de conectar para un robot omnidireccional, pero no necesariamente para un vehículo que no puede desplazarse lateralmente.

La definición de las aristas debe reflejar el modelo de movimiento real considerado.

### 4.3.29. Restricciones no holónomas

Un robot tipo automóvil no puede moverse instantáneamente en cualquier dirección. Su movimiento está condicionado por la orientación y el radio de giro.

Por ello, una línea recta entre dos poses puede ser geométricamente libre y, aun así, no ser ejecutable.

En estos casos, el planificador local puede utilizar:

- curvas de Dubins;
- curvas de Reeds-Shepp;
- integración de controles;
- primitivas de movimiento predefinidas;
- modelos cinemáticos específicos.

El grafo debe representar transiciones físicamente realizables, no solo proximidad geométrica.

### 4.3.30. Planificación para un manipulador

En un manipulador, cada vértice puede representar un vector articular:

\[
q=(q_1,q_2,\ldots,q_n)
\]

Una arista representa una transición entre dos configuraciones articulares.

El planificador debe comprobar:

- límites articulares;
- colisiones de los eslabones con el entorno;
- autocolisiones;
- continuidad del movimiento;
- restricciones adicionales de la tarea.

Dos configuraciones cercanas en el espacio articular pueden producir movimientos complejos en el espacio cartesiano.

### 4.3.31. Brazo planar de dos articulaciones

Un brazo planar con dos articulaciones rotacionales puede describirse mediante:

\[
q=(q_1,q_2)
\]

Si las longitudes de los eslabones son \(L_1\) y \(L_2\), la posición del extremo es:

\[
x=L_1\cos(q_1)+L_2\cos(q_1+q_2)
\]

\[
y=L_1\sin(q_1)+L_2\sin(q_1+q_2)
\]

Cada punto del espacio \((q_1,q_2)\) representa una postura completa del brazo, no una posición directa del efector final.

### 4.3.32. El mismo objetivo puede tener varias configuraciones

Un manipulador puede alcanzar una misma posición cartesiana mediante configuraciones diferentes.

Por ejemplo, un brazo de dos eslabones puede llegar a un punto con:

- el codo orientado hacia arriba;
- el codo orientado hacia abajo.

Estas soluciones pueden pertenecer a regiones distintas del espacio de configuraciones y tener diferentes posibilidades de colisión.

El planificador debe elegir una configuración objetivo concreta o considerar varias alternativas válidas.

### 4.3.33. Colisiones de un manipulador

Para validar una configuración de un brazo es necesario construir la geometría de sus eslabones mediante cinemática directa.

Después se comprueba si:

- el primer eslabón intersecta un obstáculo;
- el segundo eslabón intersecta un obstáculo;
- el efector final entra en una zona prohibida;
- existe autocolisión, si la geometría del robot lo permite.

Para validar una arista, esta comprobación debe repetirse en configuraciones intermedias.

### 4.3.34. Roadmap en el espacio articular

Un roadmap de un manipulador puede dibujarse en el plano \((q_1,q_2)\):

- cada punto es una configuración articular libre;
- las regiones prohibidas corresponden a colisiones en el espacio físico;
- las aristas representan interpolaciones articulares válidas;
- el camino es una secuencia de valores articulares.

Aunque el grafo se dibuje en el espacio articular, la validez de cada muestra se decide observando la geometría real del brazo.

### 4.3.35. Interpolación articular

Una transición sencilla entre dos configuraciones puede definirse como:

\[
q(\alpha)=(1-\alpha)q_i+\alpha q_j
\]

Esto produce una interpolación lineal de los ángulos o desplazamientos articulares.

Sin embargo, deben considerarse:

- la periodicidad de los ángulos;
- el sentido de giro más corto;
- los límites articulares;
- las colisiones intermedias;
- la velocidad máxima de cada articulación.

### 4.3.36. Camino, trayectoria y control

Estos tres conceptos deben distinguirse.

#### Camino

Secuencia geométrica de configuraciones sin especificar tiempos.

\[
q_0,q_1,\ldots,q_k
\]

#### Trayectoria

Asigna un tiempo a las configuraciones:

\[
q(t)
\]

Incluye velocidades y, en muchos casos, aceleraciones.

#### Control

Genera las órdenes que hacen que el robot siga la trayectoria:

- velocidades de ruedas;
- pares articulares;
- posiciones objetivo;
- señales de actuadores.

Un camino válido todavía no es una orden directamente ejecutable.

### 4.3.37. Parametrización temporal

Después de encontrar y suavizar un camino, se necesita decidir a qué velocidad recorrerlo.

La parametrización temporal debe respetar:

- velocidad máxima;
- aceleración máxima;
- límites articulares;
- continuidad;
- estabilidad;
- capacidad de seguimiento del controlador.

Dos trayectorias pueden recorrer el mismo camino geométrico con tiempos y velocidades diferentes.

### 4.3.38. Obstáculos dinámicos y replanificación

PRM clásico se adapta especialmente bien a entornos estáticos. Si aparece un obstáculo dinámico, algunas aristas del roadmap pueden dejar de ser válidas.

El sistema puede:

1. identificar las aristas afectadas;
2. eliminarlas o marcarlas como bloqueadas;
3. buscar un camino alternativo;
4. añadir nuevas muestras si el grafo queda desconectado;
5. reconstruir parcialmente el roadmap.

La replanificación combina percepción, actualización del grafo y búsqueda de caminos.

### 4.3.39. Distancia de seguridad e incertidumbre

En un sistema real, la posición del robot y de los obstáculos no se conoce con precisión perfecta.

Por ello, suele añadirse una distancia de seguridad:

- ampliando obstáculos;
- penalizando movimientos próximos a ellos;
- rechazando pasos demasiado estrechos;
- incorporando incertidumbre al coste.

El camino matemáticamente más corto no siempre es el más seguro ni el más fácil de ejecutar.

### 4.3.40. Relación con ROS 2, Nav2 y MoveIt

En un sistema robótico completo pueden coexistir varias capas:

- **Nav2** se utiliza principalmente para navegación de robots móviles;
- los planificadores globales buscan rutas sobre mapas o representaciones discretas;
- los planificadores locales generan comandos inmediatos y evitan obstáculos;
- **MoveIt** proporciona herramientas de planificación para manipuladores;
- los algoritmos basados en muestreo construyen caminos en espacios articulares de varias dimensiones;
- ROS 2 coordina mapas, transformaciones, sensores, planificadores, controladores y actuadores.

El grafo estudiado aquí representa la estructura matemática sobre la que se realiza parte de esa planificación.

### 4.3.41. Relación con Gazebo

Gazebo permite comprobar si el camino calculado puede ejecutarse en una simulación física.

Una demostración completa puede seguir esta secuencia:

1. construir el entorno y los obstáculos;
2. generar el roadmap;
3. calcular un camino libre de colisión;
4. convertirlo en una trayectoria;
5. enviar referencias al robot simulado;
6. observar errores de seguimiento, colisiones o limitaciones dinámicas.

La simulación no sustituye las validaciones matemáticas, pero permite estudiar efectos que un grafo geométrico simplificado no representa.

### 4.3.42. Errores comunes

#### Confundir el espacio físico con el espacio de configuraciones

Una configuración de un brazo no es simplemente la posición de su extremo.

#### Conectar muestras solo porque están cerca

La proximidad no garantiza que la transición esté libre de colisiones.

#### Comprobar únicamente los extremos de una arista

El movimiento puede atravesar un obstáculo entre ambos extremos.

#### Ignorar el tamaño del robot

Una ruta válida para un punto puede ser imposible para un robot con volumen.

#### Usar muy pocas muestras

El roadmap puede quedar desconectado aunque exista una solución.

#### Crear demasiadas conexiones

Aumenta mucho el número de comprobaciones de colisión sin aportar necesariamente mejores caminos.

#### Confundir camino con trayectoria

El camino no contiene por sí solo velocidades, aceleraciones ni tiempos.

#### Ignorar las restricciones cinemáticas

Una conexión geométrica puede no ser ejecutable por el robot real.

### 4.3.43. Criterios para construir un buen grafo de movimiento

Un grafo útil debería cumplir:

1. **validez:** todos los vértices pertenecen a \(\mathcal{C}_{libre}\);
2. **aristas verificadas:** cada transición se ha comprobado completa;
3. **cobertura:** las muestras representan las regiones importantes;
4. **conectividad:** el roadmap contiene alternativas suficientes;
5. **costes coherentes:** los pesos representan el objetivo de planificación;
6. **reproducibilidad:** las demostraciones usan semillas o datos estables;
7. **márgenes de seguridad:** el modelo evita rozar obstáculos;
8. **compatibilidad cinemática:** las aristas respetan el movimiento posible;
9. **eficiencia:** no se añaden comprobaciones o conexiones innecesarias;
10. **claridad semántica:** se explica qué representa cada vértice, arista y peso.

### 4.3.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un roadmap de movimiento?
2. ¿Qué diferencia existe entre \(\mathcal{C}_{libre}\) y \(\mathcal{C}_{obs}\)?
3. ¿Por qué no basta con comprobar los extremos de una arista?
4. ¿Qué función cumple el planificador local?
5. ¿Qué dos fases principales tiene PRM?
6. ¿Por qué los pasos estrechos son difíciles para el muestreo uniforme?
7. ¿Qué ventaja tiene reutilizar un roadmap?
8. ¿Qué representa una configuración de un brazo de dos articulaciones?
9. ¿Por qué un camino no es todavía una trayectoria ejecutable?
10. ¿Cómo puede afectar la aparición de un nuevo obstáculo al grafo?

---

#### 4.3.45. Código del apartado

`03_prm_robot_movil.py`: se hará más adelante, cuando se desarrollen las páginas de la wiki dedicadas a **Gazebo**, **ROS 2**, **controladores** y **descripción de robots mediante URDF/Xacro**.

La implementación futura deberá mantener una separación clara entre la parte correspondiente a los **grafos y la planificación de movimiento** y la infraestructura encargada de mover físicamente el robot simulado.

El script principal del apartado será:

```text
Grafos/04_robotica/03_prm_robot_movil.py
```

Este será el único script que se enlazará como **código principal del apartado 4.3**, porque será el responsable de construir y utilizar el grafo PRM.

Su función no será controlar directamente los motores del robot ni resolver los detalles de bajo nivel de la simulación. Su responsabilidad será exclusivamente algorítmica:

1. definir o recibir el entorno de planificación;
2. representar las configuraciones válidas del robot;
3. comprobar qué configuraciones están libres de colisión;
4. muestrear configuraciones dentro del espacio libre;
5. convertir las configuraciones válidas en vértices;
6. conectar configuraciones cercanas mediante aristas;
7. descartar las aristas cuyo movimiento local atraviese un obstáculo;
8. asignar un coste a cada movimiento;
9. añadir la configuración inicial y la configuración objetivo;
10. calcular un camino sobre el roadmap;
11. validar el camino obtenido;
12. publicar el resultado mediante ROS 2 para que otro nodo lo ejecute.

La idea general será:

```text
Entorno y obstáculos
        ↓
Muestreo de configuraciones
        ↓
Comprobación de colisiones
        ↓
Construcción del roadmap PRM
        ↓
Búsqueda del camino
        ↓
Publicación del camino en ROS 2
        ↓
Nodo controlador externo
        ↓
Robot simulado en Gazebo
```

##### Responsabilidad del script principal

El archivo `03_prm_robot_movil.py` deberá contener funciones semejantes a las siguientes:

```python
def crear_entorno():
    ...

def obtener_configuracion_inicial():
    ...

def obtener_configuracion_objetivo():
    ...

def configuracion_libre_de_colision():
    ...

def movimiento_local_libre_de_colision():
    ...

def muestrear_configuraciones():
    ...

def buscar_vecinos_cercanos():
    ...

def construir_roadmap_prm():
    ...

def conectar_inicio_y_objetivo():
    ...

def calcular_camino_astar():
    ...

def reconstruir_camino():
    ...

def calcular_longitud_camino():
    ...

def convertir_camino_a_mensaje_ros2():
    ...

def publicar_camino():
    ...

def validar_resultados():
    ...
```

El grafo deberá construirse de forma explícita:

- **vértice:** una configuración válida del robot;
- **arista:** un movimiento local posible entre dos configuraciones;
- **peso:** distancia o coste del movimiento;
- **camino:** secuencia de configuraciones desde el inicio hasta el objetivo.

Para un robot móvil sencillo, la primera versión podrá utilizar:

```text
q = (x, y)
```

En ese caso, la orientación del robot no formará parte del roadmap. El controlador externo será el encargado de orientar el robot y generar las velocidades necesarias para recorrer cada segmento.

Esta simplificación deberá explicarse de forma explícita:

> El PRM planifica la trayectoria del centro del robot en el plano. La orientación y las velocidades necesarias para seguirla son calculadas posteriormente por el controlador local.

Una versión más avanzada podrá utilizar:

```text
q = (x, y, θ)
```

pero no será necesaria para la primera demostración.

##### Comprobación de colisiones

La comprobación de colisiones no deberá ocultarse dentro del controlador.

Debe permanecer en `03_prm_robot_movil.py`, porque determina qué vértices y qué aristas forman parte del grafo.

El script deberá considerar:

- dimensiones del entorno;
- geometría de los obstáculos;
- radio o huella del robot;
- configuraciones que dejan al robot dentro de un obstáculo;
- segmentos que atraviesan obstáculos;
- separación mínima de seguridad;
- límites del espacio de trabajo.

Para un robot circular, los obstáculos podrán ampliarse artificialmente con el radio del robot. De esta manera, el robot podrá planificarse como si fuera un punto sin perder la consideración de su tamaño físico.

##### Comunicación con ROS 2

Una vez calculado el camino, el script deberá publicarlo mediante ROS 2.

Una opción adecuada para la primera versión será:

```text
Tema: /prm_path
Tipo: nav_msgs/msg/Path
```

El mensaje contendrá la secuencia ordenada de poses que el robot deberá recorrer.

```text
inicio → q1 → q2 → q3 → ... → objetivo
```

El script principal será un publicador o contendrá un nodo publicador sencillo. No deberá implementar el seguimiento del camino.

En una versión posterior también podrá utilizarse una acción ROS 2 para permitir:

- recibir información sobre el progreso;
- cancelar la ejecución;
- detectar que el robot no puede continuar;
- informar de que el objetivo se ha alcanzado;
- solicitar una nueva planificación.

##### Nodos auxiliares tratados como caja negra

La ejecución física del camino dependerá de otros nodos ROS 2 que no formarán parte del código principal de este apartado.

Estos nodos se tratarán como una **caja negra** y se desarrollarán cuando se creen las páginas específicas de Gazebo y controladores.

La arquitectura prevista será:

```text
03_prm_robot_movil.py
        │
        │ publica nav_msgs/Path
        ▼
Nodo seguidor de caminos
        │
        │ genera comandos de velocidad
        ▼
Controlador ROS 2
        │
        │ controla las ruedas
        ▼
Robot simulado en Gazebo
```

El nodo seguidor de caminos deberá:

- recibir el camino;
- consultar la posición actual del robot;
- seleccionar el siguiente punto;
- calcular el error de posición y orientación;
- generar comandos de avance y giro;
- comprobar cuándo se alcanza cada punto;
- detener el robot al llegar al objetivo.

El controlador de bajo nivel deberá:

- recibir comandos de velocidad;
- accionar las ruedas;
- actualizar las articulaciones;
- integrarse con la simulación;
- publicar la odometría y el estado del robot.

Estos nodos no deberán mezclarse con el algoritmo PRM.

##### Robot y simulación

La demostración futura utilizará un robot móvil descrito mediante URDF o Xacro.

Una estructura posible será:

```text
Grafos/
├── 04_robotica/
│   └── 03_prm_robot_movil.py
├── utils/
│   └── graph_anim.py
├── assets/
│   └── 04_robotica/
│       └── 03_prm_robot_movil.png
└── ros2/
    └── prm_robot_movil/
        ├── description/
        │   └── robot.urdf.xacro
        ├── worlds/
        │   └── entorno_prm.sdf
        ├── config/
        │   └── controllers.yaml
        ├── launch/
        │   └── prm_gazebo.launch.py
        └── prm_robot_movil/
            └── path_follower.py
```

En la wiki del apartado 4.3 solo deberá enlazarse el script:

```text
Grafos/04_robotica/03_prm_robot_movil.py
```

Los demás archivos se explicarán en las páginas dedicadas a ROS 2, URDF, Gazebo y controladores.

##### Posible ampliación con un brazo robótico

Más adelante podrá añadirse un segundo ejemplo:

```text
Grafos/04_robotica/04_brazo_2d_configuraciones.py
```

En ese caso, cada vértice representará una configuración articular:

```text
q = (θ1, θ2)
```

La cinemática inversa se tratará como un nodo auxiliar externo:

```text
Pose cartesiana objetivo
        ↓
Nodo de cinemática inversa
        ↓
Configuración articular objetivo
        ↓
PRM en el espacio (θ1, θ2)
        ↓
Trayectoria articular
        ↓
Controlador de articulaciones
        ↓
Brazo simulado en Gazebo
```

El algoritmo PRM no deberá recibir directamente una pose cartesiana si trabaja en el espacio articular. Deberá recibir una configuración inicial y una configuración objetivo.

La cinemática inversa se utilizará únicamente para convertir la pose deseada en una o varias configuraciones articulares candidatas.

---

#### 4.3.46. Resultado visual del apartado

`03_prm_robot_movil.png`: se hará más adelante, cuando se cree el código del apartado y se integre con ROS 2 y Gazebo.

El resultado visual deberá dividir claramente la explicación algorítmica y la ejecución física.

##### Visualización del grafo

La imagen principal de la wiki deberá generarse mediante el script del apartado y mostrar, como mínimo:

- límites del entorno;
- obstáculos;
- tamaño o huella del robot;
- configuraciones muestreadas;
- configuraciones rechazadas por colisión;
- vértices válidos del roadmap;
- aristas válidas;
- configuración inicial;
- configuración objetivo;
- camino final resaltado;
- longitud total del camino;
- número de vértices;
- número de aristas.

Una distribución recomendable será una imagen con dos paneles.

**Panel izquierdo: construcción del roadmap**

Deberá mostrar:

- obstáculos;
- muestras válidas;
- algunas muestras rechazadas;
- conexiones aceptadas;
- conexiones rechazadas por colisión;
- origen y objetivo.

**Panel derecho: resultado de la planificación**

Deberá mostrar:

- roadmap atenuado;
- camino final resaltado;
- configuración inicial;
- configuración objetivo;
- coste o longitud del camino;
- información resumida del grafo.

Una leyenda posible será:

| Elemento | Significado |
|---|---|
| Gris oscuro | Obstáculo |
| Blanco | Espacio libre |
| Azul | Configuración válida |
| Rojo tenue | Configuración rechazada |
| Gris claro | Arista válida del roadmap |
| Naranja | Configuración o arista examinada |
| Verde | Configuración inicial |
| Rojo | Configuración objetivo |
| Morado | Camino final |

La imagen deberá poder entenderse sin reproducir el vídeo.

##### Visualización en RViz

Cuando se realice la integración con ROS 2, también será recomendable mostrar el camino en RViz.

RViz podrá representar:

- mapa u obstáculos;
- configuración inicial;
- configuración objetivo;
- roadmap mediante marcadores;
- camino publicado;
- pose actual del robot;
- trayectoria recorrida.

El roadmap podrá publicarse mediante marcadores, mientras que el camino se publicará mediante un mensaje de tipo `nav_msgs/msg/Path`.

La visualización de RViz será complementaria. La imagen principal de la wiki seguirá siendo la representación creada por el script del apartado, porque permite explicar mejor la construcción del grafo.

##### Visualización en Gazebo

Gazebo se utilizará para mostrar que el camino calculado puede ejecutarse físicamente.

La escena deberá contener:

- el mismo entorno utilizado por el planificador;
- obstáculos equivalentes a los del script;
- el robot móvil;
- la posición inicial;
- la zona objetivo;
- colisiones activas;
- física y movimiento realista.

Gazebo no deberá ser la única visualización del apartado. Su finalidad será comprobar y mostrar la ejecución del camino, no explicar por sí solo cómo se ha construido el roadmap.

##### Coherencia entre planificador y simulación

El entorno del script y el mundo de Gazebo deberán representar la misma geometría.

Será necesario comprobar:

- misma escala;
- mismos obstáculos;
- mismo origen de coordenadas;
- mismas unidades;
- misma posición inicial;
- misma posición objetivo;
- mismo radio o huella del robot.

Si existe una transformación entre sistemas de referencia, deberá documentarse.

Por ejemplo:

```text
Mapa del planificador: frame `map`
Robot: frame `base_link`
Odometría: frame `odom`
```

El camino publicado deberá expresarse en el sistema de referencia correcto para que el controlador pueda interpretarlo.

---

#### 4.3.47. Vídeo y animación del apartado

`Vídeo de 03_prm_robot_movil.py y de la ejecución en Gazebo`: se hará más adelante, cuando estén desarrolladas las páginas de Gazebo, ROS 2, URDF y controladores.

La demostración completa deberá combinar dos partes:

1. animación de la construcción y utilización del grafo;
2. ejecución física del camino en Gazebo.

La animación del grafo y el vídeo de Gazebo no deben competir entre sí. Cada uno deberá explicar una parte distinta del proceso.

##### Primera parte: animación del roadmap PRM

La animación creada mediante `graph_anim.py` deberá mostrar:

1. aparición del entorno;
2. presentación de los obstáculos;
3. indicación del tamaño del robot;
4. generación progresiva de muestras;
5. rechazo de configuraciones en colisión;
6. incorporación de configuraciones válidas;
7. búsqueda de vecinos cercanos;
8. comprobación de movimientos locales;
9. aceptación de aristas libres;
10. rechazo de aristas que atraviesan obstáculos;
11. incorporación del inicio;
12. incorporación del objetivo;
13. ejecución resumida de A*;
14. reconstrucción del camino;
15. publicación del camino mediante ROS 2.

No será necesario mostrar individualmente todas las muestras y todas las aristas si esto hace que el vídeo sea demasiado largo.

Se podrán agrupar varias operaciones por fotograma, manteniendo algunos ejemplos individuales para explicar:

- una muestra válida;
- una muestra rechazada;
- una arista válida;
- una arista en colisión.

El último estado deberá mostrar un resumen semejante a:

```text
Roadmap construido
Vértices: ...
Aristas: ...
Componentes conectadas: ...
Longitud del camino: ... m
Camino publicado en /prm_path
```

##### Segunda parte: ejecución en Gazebo

Después de mostrar la construcción del grafo, el vídeo deberá continuar con Gazebo.

La secuencia recomendada será:

1. se inicia el mundo de Gazebo;
2. aparece el robot en la configuración inicial;
3. se muestran los obstáculos;
4. el planificador publica el camino;
5. el nodo seguidor recibe el mensaje;
6. el robot comienza a avanzar;
7. el robot corrige su orientación;
8. recorre los distintos segmentos;
9. atraviesa una zona estrecha;
10. evita los obstáculos;
11. llega a la configuración objetivo;
12. el controlador detiene el robot;
13. se confirma que el objetivo ha sido alcanzado.

Durante esta parte podrá mantenerse RViz visible en una segunda ventana para comparar:

- camino planificado;
- pose actual;
- trayectoria realmente recorrida.

##### Reparto de responsabilidades

El vídeo deberá dejar claro qué componente realiza cada tarea:

| Componente | Responsabilidad |
|---|---|
| `03_prm_robot_movil.py` | Construir el grafo y calcular el camino |
| Publicador ROS 2 | Enviar el camino |
| Nodo seguidor | Convertir el camino en referencias de movimiento |
| Controlador | Generar y aplicar las órdenes a las ruedas |
| Gazebo | Simular la física y mostrar el robot |
| RViz | Mostrar el camino, los marcos y el estado del robot |

El código del apartado se centrará en la primera fila de la tabla. Los demás componentes se tratarán como infraestructura auxiliar.

##### Posible replanificación futura

Como ampliación, se podrá introducir un obstáculo dinámico durante la ejecución.

En ese caso:

1. Gazebo mostrará un nuevo obstáculo;
2. el sistema detectará que la ruta deja de ser válida;
3. el controlador detendrá temporalmente el robot;
4. el planificador actualizará el grafo;
5. se calculará un camino alternativo;
6. se publicará la nueva ruta;
7. el robot continuará hacia el objetivo.

Esta ampliación no será obligatoria en la primera versión, pero permitirá conectar el apartado 4.3 con la replanificación estudiada en el apartado 4.2.

##### Marcador para la wiki

Cuando se grabe la demostración completa, el vídeo se insertará manualmente en este apartado.

```text
INSERTAR VÍDEO DE LA CONSTRUCCIÓN DEL ROADMAP PRM Y DE SU EJECUCIÓN EN GAZEBO AQUÍ
```

Hasta que se creen las páginas de Gazebo y controladores, estos apartados permanecerán como especificación detallada del trabajo futuro.

---

### 4.3.48. Resumen rápido

- Una configuración describe completamente el estado geométrico necesario para planificar el movimiento del robot.
- El espacio de configuraciones se divide en configuraciones libres y configuraciones en colisión.
- Los vértices representan configuraciones válidas.
- Las aristas representan movimientos locales que han superado una comprobación de colisiones.
- PRM construye un roadmap mediante muestreo y después resuelve consultas sobre ese grafo.
- Dijkstra o A* pueden buscar el camino final dentro del roadmap.
- Un robot móvil puede requerir posición y orientación; un manipulador utiliza variables articulares.
- Un camino geométrico debe suavizarse y parametrizarse temporalmente antes de convertirse en una trayectoria ejecutable.
- La planificación real debe considerar geometría, cinemática, seguridad e incertidumbre.

---

### 4.3.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las configuraciones como vértices y los movimientos locales válidos como aristas |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta la existencia de caminos, componentes desconectadas y alternativas dentro del roadmap |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar muestras, vecinos, aristas y pesos del roadmap |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Puede calcular el camino de menor coste después de construir las conexiones válidas |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Permite orientar la búsqueda dentro del roadmap mediante una heurística |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#41-por-qué-los-grafos-son-importantes-en-robótica) | Introduce las configuraciones del robot y los movimientos válidos como una aplicación de los grafos |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Presenta rutas sobre mapas discretos antes de generalizar el problema al espacio de configuraciones |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#44-grafos-para-planificación-de-tareas) | Permite combinar el movimiento físico con decisiones de más alto nivel y dependencias entre acciones |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores) | Ayuda a distinguir las configuraciones utilizadas para planificar de las variables estimadas en un grafo de optimización |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Relaciona la planificación con la necesidad de disponer de una estimación de la pose y del mapa |

---

### 4.3.50. Siguiente lectura recomendada

Después de estudiar cómo representar configuraciones, comprobar movimientos locales y construir un roadmap, las siguientes lecturas recomendadas son:

1. [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#44-grafos-para-planificación-de-tareas)  
   Para pasar de los movimientos geométricos a una secuencia de acciones, dependencias y objetivos de más alto nivel.

2. [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos)  
   Para representar objetos, lugares, propiedades y relaciones que pueden influir en la selección de tareas y movimientos.

3. [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-1-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo las relaciones entre variables también pueden expresarse mediante grafos de optimización.

4. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam)  
   Para estudiar cómo el robot estima su pose y construye el mapa que posteriormente utiliza para navegar y planificar.

> **Idea de continuidad:**  
> Este apartado busca una secuencia de configuraciones geométricamente válida. El siguiente nivel consiste en decidir qué tarea debe realizar el robot, en qué orden y qué movimientos debe ejecutar para completar cada acción.

---

---

<a id="4-4-grafos-para-planificacion-de-tareas"></a>

## 4.4. Grafos para planificación de tareas

La **planificación de tareas** estudia cómo decidir qué acciones debe realizar un robot, en qué orden deben ejecutarse y qué condiciones deben cumplirse antes de comenzar cada una.

En este contexto, un grafo dirigido puede representar una misión robótica:

- cada vértice representa una acción, tarea o estado relevante;
- cada arista dirigida representa una dependencia;
- el sentido de la arista indica qué tarea debe completarse antes;
- un orden topológico proporciona una secuencia de ejecución válida;
- las ramas del grafo permiten expresar tareas alternativas, paralelas o condicionadas.

Por ejemplo, para que un robot transporte un objeto no basta con indicar la acción «transportar». Antes debe detectar el objeto, localizarlo, acercarse, comprobar que puede agarrarlo y cerrar la pinza.

```mermaid
flowchart LR
    A["4.4. Grafos para planificación de tareas"]
    B["Acciones y dependencias"]
    C["DAG y orden topológico"]
    D["Precondiciones y efectos"]
    E["Ejecución, fallos y replanificación"]
    F["ROS 2 Actions y automatización"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#44-grafos-para-planificación-de-tareas"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#445-grafo-dirigido-de-tareas"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4410-el-grafo-de-tareas-como-dag"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4415-precondiciones-y-efectos"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4428-fallos-recuperación-y-replanificación"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4436-relación-con-ros-2-actions"
```

### 4.4.1. Idea central

Una misión robótica suele estar formada por acciones relacionadas entre sí.

Por ejemplo:

```text
detectar objeto
        ↓
acercarse
        ↓
agarrar
        ↓
transportar
        ↓
soltar
```

Estas acciones no pueden ejecutarse en cualquier orden:

- el robot no puede agarrar un objeto que todavía no ha detectado;
- no puede transportarlo si el agarre ha fallado;
- no debe soltarlo antes de alcanzar la zona de entrega;
- no puede comenzar una acción si sus condiciones previas no se cumplen.

La planificación de tareas convierte estas relaciones en un grafo explícito.

### 4.4.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. representar acciones robóticas mediante vértices;
2. representar dependencias mediante aristas dirigidas;
3. distinguir entre tarea, estado, precondición y efecto;
4. interpretar un grafo de tareas como un DAG;
5. detectar dependencias circulares;
6. calcular un orden de ejecución válido;
7. reconocer cuándo varias tareas pueden ejecutarse en paralelo;
8. representar condiciones, alternativas y recuperaciones;
9. diferenciar planificación de tareas, planificación de movimiento y control;
10. relacionar el grafo con ROS 2 Actions, planificación simbólica y automatización.

### 4.4.3. Planificación de tareas y planificación de movimiento

La planificación de tareas y la planificación de movimiento trabajan en niveles diferentes.

| Planificación de tareas | Planificación de movimiento |
|---|---|
| Decide **qué** debe hacer el robot | Decide **cómo moverse** para hacerlo |
| Usa acciones como vértices | Usa configuraciones o poses como vértices |
| Representa dependencias lógicas | Representa movimientos geométricos válidos |
| Produce un orden de acciones | Produce un camino o una trayectoria |
| Puede operar con conceptos simbólicos | Trabaja con geometría, colisiones y cinemática |

Una misión completa puede combinar ambas capas:

```text
Tarea: acercarse al objeto
        ↓
Planificador de movimiento
        ↓
Camino libre de colisiones
        ↓
Controlador
        ↓
Movimiento físico del robot
```

El grafo de tareas no necesita almacenar todos los detalles geométricos. Puede tratar la navegación, el agarre o la percepción como acciones de alto nivel.

### 4.4.4. Acción, tarea, estado y objetivo

Estos términos deben distinguirse.

#### Acción

Operación concreta que el robot puede intentar ejecutar:

```text
detectar_objeto
mover_base
cerrar_pinza
```

#### Tarea

Unidad de trabajo que puede contener una o varias acciones:

```text
recoger_objeto
entregar_pedido
inspeccionar_zona
```

#### Estado

Descripción de hechos que son verdaderos en un instante:

```text
objeto_detectado = verdadero
pinza_cerrada = falso
robot_en_zona_entrega = falso
```

#### Objetivo

Condición que se desea alcanzar:

```text
objeto_en_zona_entrega = verdadero
```

En un grafo sencillo, cada vértice puede representar directamente una acción. En modelos más avanzados también pueden aparecer estados, decisiones o submisiones.

### 4.4.5. Grafo dirigido de tareas

Un grafo de tareas puede escribirse como:

\[
G=(V,E)
\]

donde:

- \(V\) es el conjunto de tareas;
- \(E\) es el conjunto de dependencias dirigidas.

Una arista:

\[
u\rightarrow v
\]

significa:

> La tarea \(u\) debe completarse antes de que la tarea \(v\) pueda ejecutarse.

Por ejemplo:

\[
\text{detectar}\rightarrow\text{acercarse}
\]

indica que la aproximación depende de haber detectado previamente el objeto.

### 4.4.6. Qué representa un vértice

Un vértice puede representar:

- una acción atómica;
- una tarea compuesta;
- una comprobación;
- una condición de espera;
- una operación de percepción;
- una operación de navegación;
- una acción de manipulación;
- una tarea de comunicación;
- una recuperación ante un fallo;
- el inicio o el final de una misión.

El significado de los vértices debe definirse con precisión.

Por ejemplo, el vértice «agarrar objeto» podría significar:

- enviar una orden de cierre a la pinza;
- esperar a que termine la acción;
- verificar la fuerza o la posición;
- devolver éxito o fallo.

Si el significado no está bien definido, el grafo puede parecer correcto y aun así no ser ejecutable.

### 4.4.7. Qué representa una arista

Una arista dirigida puede representar distintos tipos de relación:

- precedencia temporal;
- dependencia de datos;
- necesidad de un recurso;
- condición de seguridad;
- activación de una tarea;
- transición tras un resultado;
- propagación de un fallo;
- relación entre una tarea principal y una recuperación.

La interpretación más sencilla será:

```text
A → B
```

> B no puede comenzar hasta que A haya terminado correctamente.

En ejemplos más avanzados, las aristas podrán etiquetarse:

```text
detectar ──éxito──> acercarse
detectar ──fallo──> volver_a_buscar
```

### 4.4.8. Dependencia directa y dependencia indirecta

Una dependencia es directa cuando existe una arista entre dos tareas.

```text
A → B
```

B depende directamente de A.

Una dependencia es indirecta cuando existe un camino dirigido:

```text
A → B → C
```

C depende indirectamente de A.

Aunque no exista la arista \(A\rightarrow C\), C no podrá ejecutarse antes de A porque B actúa como tarea intermedia.

Esta idea permite evitar aristas redundantes y mantener el grafo legible.

### 4.4.9. Relaciones de precedencia

La precedencia define qué acciones deben ocurrir antes que otras.

Si se escribe:

\[
u\prec v
\]

se indica que \(u\) precede a \(v\).

En una misión bien formada, la precedencia debería ser:

- coherente;
- no contradictoria;
- compatible con las precondiciones;
- suficientemente completa;
- libre de ciclos no deseados.

La relación de precedencia no obliga necesariamente a ejecutar una única tarea cada vez. Dos tareas sin dependencias entre ellas podrían ejecutarse en paralelo.

### 4.4.10. El grafo de tareas como DAG

Cuando las dependencias no contienen ciclos, el grafo es un **grafo dirigido acíclico**, o DAG.

Un DAG es adecuado para representar una misión con un inicio, varias dependencias y una finalización.

Ejemplo:

```text
iniciar sensores ──┐
                   ├──> detectar objeto ──> acercarse
cargar mapa ───────┘
```

Las dos primeras tareas pueden realizarse antes de la detección. El grafo no contiene ninguna dependencia que obligue a volver a una tarea anterior.

### 4.4.11. Por qué un ciclo puede ser un problema

Supongamos que aparecen estas dependencias:

```text
detectar → acercarse
acercarse → agarrar
agarrar → detectar
```

Entonces:

- detectar exige haber agarrado;
- agarrar exige haberse acercado;
- acercarse exige haber detectado.

Ninguna tarea puede comenzar.

El ciclo indica una dependencia circular y hace imposible obtener un orden topológico completo.

No todos los comportamientos repetitivos son errores. Un robot puede patrullar en bucle, pero esa repetición debería representarse mediante:

- una condición externa;
- una estructura de control;
- una máquina de estados;
- un nodo de repetición;
- una nueva instancia de la misión.

No conviene introducirla como una dependencia circular accidental dentro de un DAG.

### 4.4.12. Misión básica de recogida y entrega

Una misión didáctica puede utilizar las siguientes acciones:

1. activar sensores;
2. detectar objeto;
3. estimar pose del objeto;
4. planificar acercamiento;
5. acercarse;
6. verificar alcance;
7. abrir pinza;
8. agarrar;
9. verificar agarre;
10. planificar transporte;
11. transportar;
12. posicionarse para entregar;
13. soltar;
14. verificar entrega;
15. finalizar misión.

Una posible secuencia de dependencias es:

```mermaid
flowchart LR
    A["Activar sensores"]
    B["Detectar objeto"]
    C["Estimar pose"]
    D["Planificar acercamiento"]
    E["Acercarse"]
    F["Verificar alcance"]
    G["Abrir pinza"]
    H["Agarrar"]
    I["Verificar agarre"]
    J["Planificar transporte"]
    K["Transportar"]
    L["Posicionarse para entregar"]
    M["Soltar"]
    N["Verificar entrega"]
    O["Finalizar"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    G --> H
    F --> H
    H --> I
    I --> J
    J --> K
    K --> L
    L --> M
    M --> N
    N --> O
```

La acción «abrir pinza» puede ejecutarse antes de finalizar la aproximación, siempre que el sistema lo permita.

### 4.4.13. Vértices de inicio y final

Resulta útil añadir dos vértices especiales:

```text
INICIO
FIN
```

El vértice `INICIO` conecta con todas las tareas que no tienen predecesores.

El vértice `FIN` recibe aristas desde las tareas terminales.

Esto facilita:

- visualizar la misión completa;
- comprobar que todas las tareas pertenecen al mismo flujo;
- medir la duración total;
- detectar ramas que no llegan al final;
- construir una única vista del plan.

Estos vértices pueden ser conceptuales y no corresponder a acciones físicas.

### 4.4.14. Tareas disponibles

Una tarea está estructuralmente disponible cuando todos sus predecesores han terminado.

Si \(\operatorname{Pred}(v)\) es el conjunto de predecesores de \(v\), entonces:

\[
v\text{ disponible}
\iff
\forall u\in\operatorname{Pred}(v),\;u\text{ completada}
\]

Sin embargo, esto no siempre es suficiente. También deben cumplirse las precondiciones de la acción.

Por ello conviene distinguir:

- **desbloqueada por el grafo:** sus dependencias han terminado;
- **ejecutable en el mundo:** sus precondiciones son verdaderas.

### 4.4.15. Precondiciones y efectos

Una acción puede describirse mediante:

- precondiciones;
- efectos si termina con éxito;
- efectos si falla;
- recursos necesarios;
- duración o coste.

Ejemplo:

```text
Acción: agarrar_objeto

Precondiciones:
- objeto_detectado
- robot_cerca_del_objeto
- pinza_abierta

Efectos de éxito:
- objeto_agarrado
- pinza_cerrada

Efectos de fallo:
- objeto_agarrado = falso
- requiere_reintento = verdadero
```

Las aristas representan dependencias estructurales. Las precondiciones comprueban que el estado real coincide con lo esperado.

### 4.4.16. Estado simbólico de la misión

El estado puede representarse mediante un conjunto de hechos:

\[
S=\{
\text{objeto\_detectado},
\text{robot\_cerca},
\text{pinza\_abierta}
\}
\]

Cuando una acción termina, modifica el estado:

\[
S'=(S\setminus E^-)\cup E^+
\]

donde:

- \(E^-\) contiene hechos eliminados;
- \(E^+\) contiene hechos añadidos.

Por ejemplo, al cerrar correctamente la pinza:

```text
se elimina: pinza_abierta
se añade: objeto_agarrado
```

Esta representación conecta los grafos de tareas con la planificación simbólica.

### 4.4.17. Ordenamiento topológico

Un **orden topológico** es una secuencia de los vértices de un DAG en la que cada tarea aparece después de todos sus predecesores.

Si existe una arista:

\[
u\rightarrow v
\]

entonces \(u\) debe aparecer antes que \(v\).

Ejemplo:

```text
detectar → acercarse → agarrar → transportar → soltar
```

Un orden válido es:

```text
detectar, acercarse, agarrar, transportar, soltar
```

El orden topológico no indica por sí solo cuánto dura cada tarea ni cómo se ejecuta. Solo respeta las dependencias.

### 4.4.18. Algoritmo de Kahn

El algoritmo de Kahn calcula un orden topológico utilizando los grados de entrada.

Procedimiento:

1. calcular el grado de entrada de cada vértice;
2. insertar en una cola las tareas con grado de entrada cero;
3. extraer una tarea disponible;
4. añadirla al orden;
5. eliminar conceptualmente sus aristas salientes;
6. reducir el grado de entrada de sus sucesores;
7. añadir a la cola los sucesores que quedan con grado cero;
8. repetir hasta procesar todas las tareas.

Si al terminar quedan vértices sin procesar, existe al menos un ciclo.

Este algoritmo también permite mostrar de forma natural qué tareas están disponibles en cada instante.

### 4.4.19. Grado de entrada como número de dependencias pendientes

En un grafo de tareas, el grado de entrada puede interpretarse como el número de dependencias que todavía deben satisfacerse.

Ejemplo:

```text
estimar pose ───────┐
                    ├──> agarrar
abrir pinza ────────┘
```

La tarea `agarrar` tiene inicialmente grado de entrada 2.

Después de terminar `estimar pose`:

```text
dependencias pendientes = 1
```

Después de terminar `abrir pinza`:

```text
dependencias pendientes = 0
```

En ese momento queda estructuralmente disponible.

### 4.4.20. Puede existir más de un orden válido

Un DAG no siempre determina una única secuencia.

Supongamos:

```text
activar cámara ────┐
                   ├──> detectar objeto
abrir pinza ───────┘
```

Dos órdenes parciales válidos son:

```text
activar cámara, abrir pinza, detectar objeto
```

y:

```text
abrir pinza, activar cámara, detectar objeto
```

Ambos respetan las dependencias.

Cuando varias tareas tienen grado de entrada cero, el planificador puede decidir según:

- prioridad;
- duración;
- disponibilidad de recursos;
- consumo energético;
- seguridad;
- proximidad física;
- política del sistema.

### 4.4.21. Tareas paralelas

Dos tareas pueden ejecutarse en paralelo cuando:

- ninguna depende de la otra;
- sus precondiciones son compatibles;
- no compiten por un recurso exclusivo;
- la ejecución simultánea es segura.

Ejemplo:

```text
cargar mapa
activar cámara
comprobar batería
```

Estas tareas podrían comenzar simultáneamente.

El grafo expresa el paralelismo potencial, pero el ejecutor debe comprobar si existen suficientes recursos para aprovecharlo.

### 4.4.22. Barreras de sincronización

Una tarea puede necesitar que terminen varias ramas.

```text
localizar robot ──────┐
                      ├──> planificar acercamiento
estimar pose objeto ──┘
```

`planificar acercamiento` actúa como una barrera de sincronización:

- no puede comenzar tras completar solo una rama;
- debe esperar a ambas;
- su grado de entrada refleja el número de dependencias pendientes.

Este patrón es frecuente cuando una acción necesita información procedente de varios sensores o subsistemas.

### 4.4.23. Duraciones y camino crítico

Si cada tarea tiene una duración estimada \(d(v)\), puede calcularse el instante más temprano de finalización:

\[
T(v)=d(v)+
\max_{u\in\operatorname{Pred}(v)}T(u)
\]

Para una tarea sin predecesores:

\[
T(v)=d(v)
\]

La cadena de dependencias que determina la duración mínima total se denomina **camino crítico**.

Las tareas del camino crítico requieren atención especial porque retrasarlas retrasa toda la misión.

### 4.4.24. Pesos y costes de las tareas

Los vértices o las aristas pueden almacenar costes como:

- duración estimada;
- energía;
- distancia;
- riesgo;
- prioridad;
- consumo de recursos;
- probabilidad de fallo;
- coste económico;
- penalización por retraso.

Una función de coste combinada podría ser:

\[
J=
\alpha T+
\beta E+
\gamma R
\]

donde:

- \(T\) es el tiempo;
- \(E\) es el consumo energético;
- \(R\) es el riesgo;
- \(\alpha,\beta,\gamma\) son pesos elegidos según la misión.

El orden más corto no siempre es el más seguro ni el más eficiente.

### 4.4.25. Recursos compartidos

Dos tareas independientes en el grafo pueden competir por el mismo recurso.

Ejemplos:

- una única cámara;
- un brazo compartido;
- una estación de carga;
- una zona estrecha;
- una herramienta;
- un canal de comunicación;
- un operador humano.

Puede añadirse una restricción de exclusión:

```text
solo una tarea puede usar el brazo cada vez
```

Estas restricciones no siempre se representan bien mediante simples aristas de precedencia. Pueden requerir:

- recursos etiquetados;
- semáforos;
- planificadores temporales;
- nodos de reserva y liberación;
- grafos de conflicto.

### 4.4.26. Alternativas y ramas condicionales

Una misión puede contener decisiones.

Ejemplo:

```text
¿objeto detectado?
   ├── sí  → acercarse
   └── no  → cambiar punto de vista
```

Una arista puede etiquetarse con la condición que la activa.

```text
detectar ──éxito──> acercarse
detectar ──fallo──> buscar_desde_otra_posición
```

Esto amplía el DAG básico hacia un grafo de ejecución condicionado.

Para evitar ambigüedades, debe indicarse si:

- se ejecuta una sola rama;
- se ejecutan todas las ramas;
- una rama es de recuperación;
- varias ramas pueden activarse simultáneamente.

### 4.4.27. Dependencias AND y OR

En una dependencia **AND**, deben completarse todos los predecesores:

```text
A ──┐
    ├──> C
B ──┘
```

C requiere A **y** B.

En una dependencia **OR**, basta con una alternativa:

```text
detectar con cámara ──────┐
                          ├──> objeto localizado
detectar con lidar ───────┘
```

El grafo dirigido simple representa naturalmente el caso AND, porque todos los predecesores cuentan en el grado de entrada.

El caso OR necesita información adicional:

- tipos de arista;
- grupos de alternativas;
- nodos de decisión;
- condiciones de activación.

### 4.4.28. Fallos, recuperación y replanificación

Una acción robótica puede fallar por:

- pérdida de percepción;
- trayectoria bloqueada;
- objeto desplazado;
- agarre incorrecto;
- batería insuficiente;
- timeout;
- controlador no disponible;
- obstáculo inesperado.

El plan debe definir qué ocurre después.

Ejemplo:

```text
agarrar
  ├── éxito → transportar
  └── fallo → abrir pinza → reposicionar → reintentar
```

La recuperación puede:

- repetir la acción;
- ejecutar una tarea alternativa;
- volver a una fase anterior;
- solicitar ayuda;
- cancelar la misión;
- reconstruir el grafo con el nuevo estado.

### 4.4.29. Reintentos y límites

Un reintento no debe crear un bucle infinito sin control.

Conviene definir:

```text
número máximo de intentos
tiempo máximo
condición de cancelación
acción segura de salida
```

Por ejemplo:

```text
intentar agarrar como máximo 3 veces
```

Después del tercer fallo:

```text
dejar el brazo en posición segura
informar del error
finalizar la misión como fallida
```

La repetición pertenece al ejecutor o a una estructura de control supervisada, aunque el grafo pueda representar la rama de recuperación.

### 4.4.30. Planificación jerárquica de tareas

Una tarea de alto nivel puede descomponerse en subtareas.

Ejemplo:

```text
ENTREGAR OBJETO
├── localizar objeto
├── recoger objeto
│   ├── acercarse
│   ├── abrir pinza
│   ├── cerrar pinza
│   └── verificar agarre
└── depositar objeto
    ├── navegar a destino
    ├── posicionar brazo
    ├── abrir pinza
    └── verificar entrega
```

La planificación jerárquica evita construir un único grafo enorme.

Cada tarea compuesta puede tener:

- su propio subgrafo;
- condiciones de entrada;
- condiciones de salida;
- estrategias alternativas;
- políticas de recuperación.

### 4.4.31. Tareas atómicas y tareas compuestas

Una tarea atómica es ejecutada directamente por un componente:

```text
cerrar_pinza
```

Una tarea compuesta se descompone:

```text
recoger_objeto
```

La distinción depende del nivel de abstracción.

Para el planificador de tareas, «navegar hasta la mesa» puede ser atómica. Internamente, Nav2 puede ejecutar planificación global, control local y recuperación.

Esto permite tratar subsistemas complejos como cajas negras con una interfaz bien definida.

### 4.4.32. Relación con máquinas de estados

Una máquina de estados representa:

- estados del sistema;
- transiciones provocadas por eventos;
- comportamientos asociados a cada estado.

Un grafo de tareas representa principalmente:

- acciones pendientes;
- dependencias;
- orden de ejecución;
- paralelismo potencial.

Ambos modelos pueden combinarse:

- el grafo determina qué tarea debe ejecutarse;
- una máquina de estados controla el ciclo interno de una tarea;
- los resultados de la máquina activan nuevas ramas del grafo.

### 4.4.33. Relación con árboles de comportamiento

Un árbol de comportamiento organiza nodos mediante estructuras como:

- secuencia;
- selector;
- paralelo;
- condición;
- acción.

Resulta adecuado para ejecución reactiva.

El grafo de tareas es especialmente claro para:

- visualizar dependencias;
- analizar precedencias;
- calcular órdenes topológicos;
- estudiar el paralelismo;
- detectar ciclos;
- estimar el camino crítico.

Un plan puede convertirse en una estructura ejecutable mediante un árbol de comportamiento, pero ambos modelos no son idénticos.

### 4.4.34. Relación con redes de Petri

Las redes de Petri son útiles cuando se desea representar:

- concurrencia;
- sincronización;
- recursos;
- eventos;
- bloqueos;
- consumo y producción de condiciones.

En una red de Petri:

- los lugares representan condiciones o recursos;
- las transiciones representan acciones;
- las marcas representan el estado actual.

Un DAG de tareas es más sencillo y adecuado para una primera introducción. Las redes de Petri permiten modelar comportamientos concurrentes más complejos.

### 4.4.35. Relación con planificación simbólica

La planificación simbólica describe acciones mediante:

- precondiciones;
- efectos;
- estado inicial;
- objetivo.

El planificador busca una secuencia que transforme el estado inicial en un estado que satisfaga el objetivo.

El resultado puede convertirse en un grafo de tareas:

```text
estado inicial
      ↓
acciones seleccionadas
      ↓
dependencias y orden
      ↓
ejecución de la misión
```

El grafo permite inspeccionar y ejecutar el plan, mientras que el planificador simbólico decide qué acciones son necesarias.

### 4.4.36. Relación con ROS 2 Actions

Una acción de ROS 2 resulta apropiada para tareas que:

- tardan un tiempo en completarse;
- proporcionan información de progreso;
- pueden cancelarse;
- producen un resultado final.

Ejemplos:

```text
navegar hasta una pose
seguir una trayectoria
mover un brazo
agarrar un objeto
inspeccionar una zona
```

Un vértice del grafo puede activar una acción de ROS 2 y esperar:

```text
objetivo enviado
      ↓
feedback
      ↓
resultado: éxito, fallo o cancelación
```

El resultado determina qué vértices quedan disponibles después.

### 4.4.37. Objetivo, feedback y resultado

Una tarea ejecutada mediante una acción puede tener tres flujos principales.

#### Objetivo

Describe qué debe realizarse:

```text
navegar a la zona de carga
```

#### Feedback

Informa del progreso:

```text
distancia restante
porcentaje completado
fase actual
```

#### Resultado

Indica cómo terminó:

```text
éxito
fallo
cancelado
timeout
```

El grafo no necesita implementar el controlador interno. Puede tratar la acción como una caja negra y utilizar su resultado para avanzar por la misión.

### 4.4.38. Ejecutor del grafo de tareas

El ejecutor es el componente que transforma el grafo estático en una misión activa.

Debe mantener, como mínimo, los conjuntos:

```text
pendientes
disponibles
en ejecución
completadas
fallidas
canceladas
```

En cada ciclo:

1. actualiza el resultado de las tareas activas;
2. marca las tareas terminadas;
3. comprueba las dependencias;
4. evalúa precondiciones;
5. selecciona nuevas tareas;
6. reserva recursos;
7. inicia su ejecución;
8. activa recuperaciones cuando sea necesario.

El grafo describe las relaciones. El ejecutor administra el estado dinámico.

### 4.4.39. Robots manipuladores

En una misión de manipulación pueden aparecer tareas como:

```text
detectar objeto
estimar pose
seleccionar agarre
planificar movimiento
abrir pinza
aproximar
cerrar pinza
verificar agarre
transportar
colocar
retirar brazo
```

Cada acción puede delegarse en subsistemas diferentes:

- percepción;
- cinemática inversa;
- planificación de movimiento;
- controlador articular;
- sensor de fuerza;
- pinza.

El grafo coordina estos subsistemas sin sustituirlos.

### 4.4.40. Planificación de tareas multi-robot

En una misión con varios robots también debe decidirse quién ejecuta cada tarea.

Puede representarse mediante atributos:

```text
inspeccionar_A → robot_1
transportar_caja → robot_2
abrir_puerta → robot_3
```

El problema combina:

- dependencias entre tareas;
- asignación de robots;
- capacidades;
- tiempos;
- distancias;
- recursos compartidos;
- comunicación;
- sincronización.

Una tarea puede requerir dos robots simultáneamente:

```text
levantar carga pesada
```

En ese caso es necesaria una barrera de sincronización antes de comenzar.

### 4.4.41. Validación de un plan

Antes de ejecutar el grafo conviene comprobar:

1. que todos los vértices tienen un identificador único;
2. que todas las aristas conectan tareas existentes;
3. que no hay ciclos no permitidos;
4. que existe al menos una tarea inicial;
5. que las tareas terminales llegan al final;
6. que toda tarea es alcanzable desde el inicio;
7. que las precondiciones pueden llegar a satisfacerse;
8. que los recursos solicitados existen;
9. que las ramas de fallo tienen una salida segura;
10. que el plan puede completarse bajo las hipótesis consideradas.

Una validación estructural correcta no garantiza que el mundo real evolucione como se esperaba, pero evita muchos errores antes de comenzar.

### 4.4.42. Errores comunes

#### Dibujar flechas sin definir su significado

Debe quedar claro si indican precedencia, éxito, fallo o transferencia de datos.

#### Confundir una acción con un estado

«Objeto agarrado» es un estado. «Agarrar objeto» es una acción.

#### Construir un ciclo accidental

Una dependencia circular puede impedir que la misión comience.

#### Suponer que existe un único orden

Un DAG puede permitir varias secuencias y tareas paralelas.

#### Ignorar precondiciones

Una tarea desbloqueada por el grafo puede no ser ejecutable en el estado actual.

#### No comprobar los resultados

Enviar una orden no significa que la acción haya terminado con éxito.

#### Mezclar planificación y control

El grafo debe coordinar acciones, no implementar todos los controladores.

#### No diseñar recuperaciones

Las acciones físicas pueden fallar y el plan debe contemplarlo.

#### Permitir reintentos infinitos

Toda repetición debe tener límites y una salida segura.

#### Ignorar recursos compartidos

Dos tareas paralelas pueden competir por el mismo sensor, herramienta o zona.

### 4.4.43. Criterios para construir un buen grafo de tareas

Un grafo de tareas útil debería cumplir:

1. **dirección clara:** cada flecha tiene un significado definido;
2. **ausencia de ciclos accidentales:** el plan principal puede ordenarse;
3. **acciones bien delimitadas:** cada vértice tiene entrada, ejecución y resultado;
4. **precondiciones explícitas:** se conoce cuándo una tarea es ejecutable;
5. **efectos definidos:** se conoce cómo cambia el estado;
6. **fallos contemplados:** existen recuperaciones o salidas seguras;
7. **paralelismo controlado:** las tareas simultáneas no compiten de forma insegura;
8. **recursos identificados:** cada tarea declara lo que necesita;
9. **niveles de abstracción coherentes:** no se mezclan detalles incompatibles;
10. **observabilidad:** el ejecutor puede conocer el estado de cada tarea;
11. **cancelación segura:** una misión puede detenerse de manera controlada;
12. **trazabilidad:** puede explicarse por qué se ejecutó cada acción.

### 4.4.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un grafo de tareas?
2. ¿Qué significa una arista dirigida \(A\rightarrow B\)?
3. ¿Por qué suele utilizarse un DAG?
4. ¿Qué indica el grado de entrada de una tarea?
5. ¿Cuándo queda disponible una tarea?
6. ¿Qué diferencia existe entre dependencia y precondición?
7. ¿Puede haber más de un orden topológico válido?
8. ¿Cuándo pueden ejecutarse dos tareas en paralelo?
9. ¿Qué ocurre si el grafo contiene un ciclo?
10. ¿Qué diferencia existe entre una tarea atómica y una compuesta?
11. ¿Cómo se representa una rama de recuperación?
12. ¿Qué aporta una acción de ROS 2 al ejecutar un vértice?
13. ¿Por qué el grafo no debe implementar directamente el controlador?
14. ¿Qué información adicional necesita una dependencia OR?
15. ¿Qué comprobaciones deben realizarse antes de ejecutar una misión?

---

### 4.4.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `04_planificacion_tareas_robot.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/04_planificacion_tareas_robot.py)

Este script representa una misión robótica mediante un **grafo dirigido acíclico**:

- cada vértice es una tarea;
- cada arista dirigida es una dependencia;
- las tareas almacenan duración, categoría, recurso y resultado programado;
- las aristas pueden activarse siempre, tras un éxito o tras un fallo;
- el ejecutor permite tareas paralelas siempre que no compartan el mismo recurso;
- el primer control de agarre falla de forma programada y activa una rama de recuperación;
- al terminar se calcula el camino crítico del subgrafo realmente ejecutado.

La misión contiene acciones de percepción, planificación, navegación, manipulación, verificación y recuperación. Entre las acciones principales aparecen:

```text
detectar objeto
→ acercarse al objeto
→ agarrar el objeto
→ transportar el objeto
→ soltar el objeto
```

Además, se incluyen tareas auxiliares como la activación de sensores, la carga del mapa, la estimación de la pose, las comprobaciones de agarre y la recuperación tras un fallo.

#### Creación del grafo de tareas

La función `crear_grafo_mision()` construye el `DiGraph`, añade los atributos de cada tarea y crea las dependencias dirigidas con su condición de activación.

```python
def crear_grafo_mision():
    """Crea el DAG de una misión robótica de recogida y entrega."""

    graph = nx.DiGraph()

    for node, attributes in TASKS.items():
        node_attributes = dict(attributes)
        node_attributes.setdefault("programmed_result", SUCCESS)
        graph.add_node(node, **node_attributes)

    for origin, destination, condition in DEPENDENCIES:
        graph.add_edge(
            origin,
            destination,
            condition=condition,
            label=(
                ""
                if condition == ALWAYS
                else "éxito" if condition == SUCCESS else "fallo"
            ),
        )

    graph.graph["resource_order"] = list(RESOURCE_ORDER)
    graph.graph["resource_labels"] = dict(RESOURCE_LABELS)
    graph.graph["start_node"] = "INI"
    graph.graph["end_node"] = "FIN"

    return graph
```

Los vértices se definen en el diccionario `TASKS`. Cada tarea almacena información como:

```python
{
    "name": "Detectar objeto",
    "short_name": "Detectar",
    "category": "percepcion",
    "duration": 3,
    "resource": "camara",
}
```

Las dependencias se definen como ternas:

```text
(origen, destino, condición)
```

Por ejemplo:

```python
("SEN", "DET", ALWAYS)
("VAG1", "PLT", SUCCESS)
("VAG1", "REC1", FAILURE)
```

La primera dependencia indica que la detección requiere que los sensores estén activados. Las otras dos expresan una bifurcación condicionada: si la primera verificación del agarre termina con éxito se continúa hacia el transporte; si falla, se activa la recuperación.

#### Validación estructural del plan

Antes de simular la misión se comprueba que el grafo sea dirigido, acíclico, alcanzable desde `INI` y capaz de conducir a `FIN`.

```python
def validar_grafo_tareas(graph):
    """Valida la estructura estática del grafo antes de ejecutarlo."""

    if not graph.is_directed():
        raise ValueError("La misión debe representarse con un grafo dirigido.")

    if not nx.is_directed_acyclic_graph(graph):
        cycle = nx.find_cycle(graph, orientation="original")
        raise ValueError(f"El grafo de tareas contiene un ciclo: {cycle}")

    start_node = graph.graph["start_node"]
    end_node = graph.graph["end_node"]

    if graph.in_degree(start_node) != 0:
        raise ValueError("La tarea INI no puede tener predecesores.")

    if graph.out_degree(end_node) != 0:
        raise ValueError("La tarea FIN no puede tener sucesores.")

    unreachable = [
        node
        for node in graph.nodes()
        if node != start_node and not nx.has_path(graph, start_node, node)
    ]

    if unreachable:
        raise ValueError(
            "Todas las tareas deben ser alcanzables desde INI: "
            + ", ".join(unreachable)
        )

    dead_ends = [
        node
        for node in graph.nodes()
        if node != end_node and not nx.has_path(graph, node, end_node)
    ]

    if dead_ends:
        raise ValueError(
            "Todas las tareas deben poder conducir a FIN: "
            + ", ".join(dead_ends)
        )

    for node, data in graph.nodes(data=True):
        if data.get("duration", -1) < 0:
            raise ValueError(f"La duración de {node} no puede ser negativa.")

        if not data.get("resource"):
            raise ValueError(f"La tarea {node} debe declarar un recurso.")

    valid_conditions = {ALWAYS, SUCCESS, FAILURE}

    for origin, destination, data in graph.edges(data=True):
        condition = data.get("condition", ALWAYS)

        if condition not in valid_conditions:
            raise ValueError(
                f"Condición desconocida en {origin}→{destination}: {condition}"
            )

    return {
        "topological_order": list(nx.topological_sort(graph)),
        "number_of_tasks": graph.number_of_nodes(),
        "number_of_dependencies": graph.number_of_edges(),
    }
```

Esta validación también calcula un orden topológico y devuelve el número de tareas y dependencias.

#### Comprobación de dependencias

La función siguiente distingue entre:

- dependencias obligatorias de tipo AND;
- ramas condicionales activadas por éxito o fallo.

```python
def dependencias_satisfechas(
    graph,
    node,
    statuses,
    triggered_condition_edges,
):
    """Comprueba dependencias AND y activaciones condicionales OR."""

    incoming = list(graph.in_edges(node, data=True))

    if not incoming:
        return True

    always_edges = [
        (origin, destination)
        for origin, destination, data in incoming
        if data.get("condition", ALWAYS) == ALWAYS
    ]

    conditional_edges = [
        (origin, destination)
        for origin, destination, data in incoming
        if data.get("condition", ALWAYS) != ALWAYS
    ]

    always_ready = all(
        statuses[origin] == COMPLETED
        for origin, _ in always_edges
    )

    if not always_ready:
        return False

    if not conditional_edges:
        return True

    return any(
        edge in triggered_condition_edges
        for edge in conditional_edges
    )
```

Una tarea con varias dependencias permanentes solo queda preparada cuando todas se han completado. En cambio, si recibe varias aristas condicionales, basta con que se haya activado la rama correspondiente al resultado producido.

#### Obtención de las tareas disponibles

```python
def obtener_tareas_disponibles(
    graph,
    statuses,
    triggered_condition_edges,
):
    """Devuelve las tareas pendientes cuyas dependencias están satisfechas."""

    return [
        node
        for node in graph.nodes()
        if statuses[node] == PENDING
        and dependencias_satisfechas(
            graph=graph,
            node=node,
            statuses=statuses,
            triggered_condition_edges=triggered_condition_edges,
        )
    ]
```

Esta función recorre las tareas pendientes y selecciona aquellas cuyas dependencias ya están satisfechas. El conjunto puede contener varias tareas simultáneamente, lo que permite representar paralelismo.

#### Activación de ramas según el resultado

```python
def activar_dependencias_por_resultado(
    graph,
    node,
    result,
    satisfied_edges,
    triggered_condition_edges,
    inactive_condition_edges,
):
    """Actualiza aristas satisfechas, activadas e inactivas tras una tarea."""

    recent_edges = set()

    for _, successor, data in graph.out_edges(node, data=True):
        edge = (node, successor)
        condition = data.get("condition", ALWAYS)

        if condition == ALWAYS:
            if result == SUCCESS:
                satisfied_edges.add(edge)
                recent_edges.add(edge)
            continue

        if condition == result:
            triggered_condition_edges.add(edge)
            satisfied_edges.add(edge)
            recent_edges.add(edge)
        else:
            inactive_condition_edges.add(edge)

    return recent_edges
```

Cuando una tarea termina:

- las aristas permanentes se satisfacen si la tarea tuvo éxito;
- la rama que coincide con el resultado se activa;
- las ramas incompatibles quedan inactivas.

Esto permite representar el fallo del primer agarre sin introducir un ciclo. La recuperación se desarrolla mediante nuevas tareas:

```text
VAG1
  └─ fallo → REC1 → REC2 → AGR2 → VAG2
```

#### Cálculo del camino crítico activo

El camino crítico no se calcula sobre ramas que nunca llegaron a ejecutarse. Primero se construye el subgrafo activo y después se acumulan las duraciones según el orden topológico.

```python
def calcular_camino_critico_activo(
    graph,
    statuses,
    triggered_condition_edges,
):
    """Calcula el camino crítico del subgrafo realmente ejecutado."""

    executed_nodes = {
        node
        for node, status in statuses.items()
        if status in {COMPLETED, FAILED}
    }

    active_graph = nx.DiGraph()

    for node in executed_nodes:
        active_graph.add_node(node, **graph.nodes[node])

    for origin, destination, data in graph.edges(data=True):
        if origin not in executed_nodes or destination not in executed_nodes:
            continue

        condition = data.get("condition", ALWAYS)

        if condition == ALWAYS or (origin, destination) in triggered_condition_edges:
            active_graph.add_edge(origin, destination)

    order = list(nx.topological_sort(active_graph))
    earliest_finish = {}
    predecessor = {}

    for node in order:
        duration = active_graph.nodes[node].get("duration", 0)
        incoming = list(active_graph.predecessors(node))

        if not incoming:
            earliest_finish[node] = duration
            predecessor[node] = None
            continue

        best_predecessor = max(
            incoming,
            key=lambda candidate: earliest_finish[candidate],
        )

        earliest_finish[node] = (
            earliest_finish[best_predecessor] + duration
        )
        predecessor[node] = best_predecessor

    end_node = graph.graph["end_node"]

    if end_node not in predecessor:
        raise ValueError("FIN no pertenece al subgrafo ejecutado.")

    critical_path = [end_node]
    current = end_node

    while predecessor[current] is not None:
        current = predecessor[current]
        critical_path.append(current)

    critical_path.reverse()

    critical_edges = {
        (origin, destination)
        for origin, destination in zip(
            critical_path[:-1],
            critical_path[1:],
        )
    }

    return {
        "path": critical_path,
        "nodes": set(critical_path),
        "edges": critical_edges,
        "duration": earliest_finish[end_node],
        "active_graph": active_graph,
    }
```

La función obtiene:

- el camino crítico;
- sus vértices;
- sus aristas;
- su duración;
- el subgrafo realmente ejecutado.

En esta demostración, el camino crítico incluye la recuperación activada tras el primer agarre fallido.

#### Validación de la ejecución

Al terminar se comprueba que la simulación haya alcanzado `FIN`, que el primer agarre haya fallado, que la recuperación se haya activado, que el segundo agarre haya tenido éxito y que ningún recurso se haya usado simultáneamente por dos tareas.

```python
def validar_ejecucion(graph, result):
    """Comprueba los resultados esenciales de la simulación."""

    statuses = result["statuses"]

    if statuses["FIN"] != COMPLETED:
        raise ValueError("La misión debe alcanzar FIN.")

    if statuses["VAG1"] != FAILED:
        raise ValueError("El primer control de agarre debe fallar.")

    if statuses["VAG2"] != COMPLETED:
        raise ValueError("El segundo control de agarre debe tener éxito.")

    if ("VAG1", "REC1") not in result["triggered_condition_edges"]:
        raise ValueError("El fallo debe activar la rama de recuperación.")

    if ("VAG1", "PLT") not in result["inactive_condition_edges"]:
        raise ValueError("La rama de éxito del primer intento debe desactivarse.")

    if ("VAG2", "PLT") not in result["triggered_condition_edges"]:
        raise ValueError("El segundo agarre debe desbloquear el transporte.")

    if result["total_duration"] <= 0:
        raise ValueError("La duración total debe ser positiva.")

    if result["critical_path"][0] != "INI":
        raise ValueError("El camino crítico debe comenzar en INI.")

    if result["critical_path"][-1] != "FIN":
        raise ValueError("El camino crítico debe terminar en FIN.")

    intervals_by_resource = {}

    for node, start_time in result["start_times"].items():
        duration = graph.nodes[node]["duration"]

        if duration == 0:
            continue

        resource = graph.nodes[node]["resource"]
        interval = (
            start_time,
            result["end_times"][node],
            node,
        )
        intervals_by_resource.setdefault(resource, []).append(interval)

    for resource, intervals in intervals_by_resource.items():
        intervals.sort()

        for first, second in zip(intervals[:-1], intervals[1:]):
            if first[1] > second[0]:
                raise ValueError(
                    f"El recurso {resource} se usa simultáneamente por "
                    f"{first[2]} y {second[2]}."
                )
```

Los resultados deterministas de la demostración son:

| Resultado | Valor |
|---|---:|
| Tareas | 21 |
| Dependencias | 23 |
| Duración total | 34 unidades |
| Tareas inicialmente paralelas | `SEN`, `MAP`, `AP0` |
| Fallo programado | `VAG1` |
| Rama de recuperación | `REC1 → REC2 → AGR2 → VAG2` |
| Estados de la animación | 93 |

---

### 4.4.46. Resultado visual

![Planificación de tareas de una misión robótica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/04_planificacion_tareas_robot.png)

La imagen representa el estado final de la misión.

En la parte superior aparece el grafo dirigido completo. Los vértices corresponden a tareas y las flechas muestran sus dependencias. El camino crítico activo se resalta y atraviesa la rama de recuperación, ya que la primera verificación del agarre termina con fallo.

La rama directa entre `VAG1` y `PLT` queda atenuada porque no llegó a activarse. En su lugar, la ejecución continúa por:

```text
VAG1 → REC1 → REC2 → AGR2 → VAG2 → PLT
```

El panel izquierdo resume el estado final:

- tiempo total igual a 34;
- ninguna tarea disponible;
- ninguna tarea en ejecución;
- 20 tareas completadas;
- una tarea fallida.

La parte inferior muestra una línea temporal por recursos. En ella pueden observarse:

- la ejecución paralela inicial de `SEN`, `MAP` y `AP0`;
- el uso exclusivo de la cámara, el cómputo, la base móvil, el brazo y la verificación;
- la duración de cada tarea;
- el instante final de la misión.

---

### 4.4.47. Vídeo o demostración visual

[04_planificacion_tareas_robot.webm](https://github.com/user-attachments/assets/3c251915-bbc7-49c0-b607-cd748e586c5e)

El vídeo debe mostrar la animación completa desde la validación inicial del DAG hasta el resumen final.

Durante la reproducción se observa:

1. la presentación del grafo completo;
2. la activación de `INI`;
3. el desbloqueo simultáneo de `SEN`, `MAP` y `AP0`;
4. la ejecución paralela de tareas que utilizan recursos diferentes;
5. la aparición progresiva de nuevas tareas disponibles;
6. la reducción de dependencias pendientes;
7. la ejecución de percepción, planificación, navegación y manipulación;
8. el fallo programado de `VAG1`;
9. la desactivación de la rama directa de éxito;
10. la activación de la rama de recuperación;
11. el segundo intento de agarre;
12. la continuación hacia el transporte y la entrega;
13. la llegada a `FIN`;
14. el resaltado del camino crítico activo;
15. el resumen temporal y el uso de recursos.

La animación permite comprender que el grafo no es solamente una lista fija de acciones. Durante la ejecución, las tareas cambian de estado, compiten por recursos, desbloquean sucesoras y activan ramas distintas según su resultado.

---

### 4.4.48. Resumen rápido

- Las acciones de una misión pueden representarse como vértices de un grafo dirigido.
- Las aristas expresan dependencias y precedencias.
- Un DAG permite calcular un orden topológico.
- El grado de entrada indica cuántas dependencias estructurales permanecen pendientes.
- Varias tareas pueden quedar disponibles simultáneamente.
- La ausencia de una dependencia no garantiza que dos tareas puedan ejecutarse en paralelo: también deben comprobarse recursos y seguridad.
- Las precondiciones describen cuándo una acción puede ejecutarse.
- Los efectos describen cómo cambia el estado tras la acción.
- Las ramas condicionadas permiten diferenciar éxito, fallo y recuperación.
- Las tareas compuestas pueden descomponerse en subgrafos.
- ROS 2 Actions permite ejecutar acciones largas con objetivo, feedback, cancelación y resultado.
- El grafo coordina los subsistemas; los controladores y planificadores especializados pueden tratarse como cajas negras.

---

### 4.4.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las acciones como vértices y las dependencias como aristas dirigidas |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce los grafos dirigidos y los DAG utilizados para representar precedencias |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Ayuda a interpretar cadenas de dependencias y a detectar ciclos que bloquean la misión |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar tareas, sucesores, predecesores, atributos y estados |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico) | Proporciona el algoritmo principal para obtener un orden de ejecución válido |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#41-por-qué-los-grafos-son-importantes-en-robótica) | Presenta los grafos de tareas como una de las representaciones fundamentales en robótica |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Una tarea de navegación puede convertirse en un vértice ejecutado por un planificador y un controlador externos |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Las tareas de acercamiento, agarre o colocación pueden delegar en planificadores geométricos |
| [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos) | Aporta objetos, lugares, propiedades y relaciones que pueden utilizarse para seleccionar y parametrizar tareas |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Las tareas de navegación dependen de la pose y del mapa estimados por el sistema |

---

### 4.4.50. Siguiente lectura recomendada

Después de estudiar cómo representar acciones, dependencias, precondiciones y órdenes de ejecución, las siguientes lecturas recomendadas son:

1. [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos)  
   Para representar los objetos, lugares, propiedades y relaciones que permiten al robot decidir qué tareas tienen sentido.

2. [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo las relaciones entre variables pueden utilizarse no solo para ordenar acciones, sino también para formular problemas de estimación y optimización.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam)  
   Para estudiar cómo el robot obtiene el mapa y la pose que necesitan muchas tareas de navegación y manipulación.

4. [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#71-librerías-y-herramientas-de-optimización-de-grafos)  
   Para conocer herramientas que permiten implementar, visualizar y analizar estructuras de grafos dentro de sistemas robóticos.

> **Idea de continuidad:**  
> El grafo de tareas indica qué acciones deben ejecutarse y en qué orden. El siguiente apartado añade conocimiento semántico para que el robot pueda razonar sobre qué objetos existen, dónde están y qué relaciones mantienen.

---

---

<a id="4-5-grafos-de-conocimiento-y-grafos-semanticos"></a>

## 4.5. Grafos de conocimiento y grafos semánticos

Un robot no solo necesita conocer coordenadas, distancias o trayectorias. También debe representar **qué objetos existen**, **dónde se encuentran**, **qué propiedades tienen**, **cómo se relacionan entre sí** y **qué acciones pueden realizarse sobre ellos**.

Un grafo semántico permite expresar este conocimiento mediante entidades y relaciones:

- los vértices representan objetos, lugares, personas, robots, clases o conceptos;
- las aristas representan relaciones con significado;
- las etiquetas indican qué tipo de relación une a cada par de entidades;
- los atributos almacenan propiedades como color, tamaño, identificador o nivel de confianza;
- las consultas permiten recuperar información útil para percepción, razonamiento y planificación.

Por ejemplo:

```text
taza ──está_encima_de──> mesa
mesa ──está_en──> cocina
persona ──quiere──> taza
robot ──puede_agarrar──> taza
taza ──es_un──> recipiente
```

El grafo no se limita a almacenar datos aislados. Permite combinar hechos para responder preguntas como:

```text
¿Dónde está la taza que quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué objetos hay en la cocina?
¿Qué acción debería ejecutarse para entregar la taza?
```

```mermaid
flowchart LR
    A["4.5. Grafos de conocimiento y grafos semánticos"]
    B["Entidades y relaciones"]
    C["Triples semánticas"]
    D["Percepción y actualización"]
    E["Consultas e inferencia"]
    F["Planificación de tareas e IA"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#457-qué-representa-un-vértice"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#456-representación-mediante-triples"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4519-de-la-percepción-al-grafo"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4525-consultas-sobre-el-grafo"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4532-relación-con-la-planificación-de-tareas"
```

### 4.5.1. Idea central

Un robot percibe el mundo mediante sensores, pero los sensores producen medidas:

```text
imagen
nube de puntos
distancia
pose
detección
segmentación
```

Para actuar de forma inteligente, esas medidas deben convertirse en conocimiento interpretable.

Por ejemplo, una cámara puede detectar una región rectangular y clasificarla como «taza». Sin embargo, el robot también necesita saber:

- que se trata de un objeto concreto;
- que está sobre una mesa;
- que la mesa se encuentra en la cocina;
- que una persona quiere esa taza;
- que la taza puede agarrarse;
- que está limpia o sucia;
- que puede contener líquido;
- que no debe confundirse con otras tazas.

El grafo semántico organiza toda esa información alrededor de entidades y relaciones explícitas.

### 4.5.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir entre datos sensoriales y conocimiento semántico;
2. representar objetos, lugares y agentes mediante vértices;
3. representar relaciones mediante aristas dirigidas y etiquetadas;
4. interpretar una relación como una triple sujeto–predicado–objeto;
5. distinguir entre clases e instancias;
6. diferenciar atributos de relaciones;
7. representar relaciones espaciales, funcionales y sociales;
8. almacenar confianza, procedencia y tiempo;
9. actualizar el grafo cuando cambia el entorno;
10. realizar consultas mediante recorridos y patrones;
11. obtener nuevos hechos mediante reglas de inferencia;
12. relacionar percepción, planificación de tareas e inteligencia artificial.

### 4.5.3. Del mundo físico al mundo semántico

Una representación geométrica responde preguntas como:

```text
¿Dónde está el objeto?
¿Cuál es su pose?
¿A qué distancia se encuentra?
```

Una representación semántica responde preguntas como:

```text
¿Qué es el objeto?
¿Para qué sirve?
¿A quién pertenece?
¿Qué relación mantiene con otros objetos?
¿Qué puede hacer el robot con él?
```

Ambas representaciones son complementarias.

| Representación geométrica | Representación semántica |
|---|---|
| Coordenadas | Identidad |
| Distancias | Clases |
| Poses | Propiedades |
| Obstáculos | Funciones |
| Trayectorias | Relaciones |
| Colisiones | Contexto |
| Mapas métricos | Significado |

Un robot doméstico puede necesitar ambas:

```text
Semántica: la taza está sobre la mesa de la cocina
Geometría: la taza está en (x, y, z) respecto al mapa
```

### 4.5.4. Grafo semántico y grafo de conocimiento

Los términos están relacionados, aunque no siempre se utilizan exactamente igual.

Un **grafo semántico** destaca que las relaciones poseen un significado explícito:

```text
taza ──encima_de──> mesa
```

Un **grafo de conocimiento** suele incluir además:

- identificadores persistentes;
- clases y jerarquías;
- propiedades;
- procedencia;
- reglas;
- consultas;
- integración de múltiples fuentes;
- información temporal;
- mecanismos de inferencia.

En este apartado se utilizará una interpretación práctica:

> Un grafo de conocimiento robótico es un grafo semántico que almacena entidades del entorno, relaciones significativas y metadatos suficientes para consultar, actualizar y utilizar ese conocimiento.

### 4.5.5. Modelo formal

Un grafo semántico dirigido y etiquetado puede escribirse como:

\[
G=(V,E,\tau_V,\tau_E,A)
\]

donde:

- \(V\) es el conjunto de entidades;
- \(E\subseteq V\times V\) es el conjunto de relaciones;
- \(\tau_V\) asigna un tipo a cada vértice;
- \(\tau_E\) asigna una etiqueta semántica a cada arista;
- \(A\) contiene atributos y metadatos.

Ejemplo:

```text
V = {taza_1, mesa_1, cocina, robot, persona_1}
```

```text
E = {
    taza_1 → mesa_1,
    mesa_1 → cocina,
    persona_1 → taza_1,
    robot → taza_1
}
```

Las etiquetas aclaran el significado:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
persona_1 ──quiere──> taza_1
robot ──puede_agarrar──> taza_1
```

### 4.5.6. Representación mediante triples

Una relación semántica puede representarse como una triple:

\[
(\text{sujeto},\text{predicado},\text{objeto})
\]

Por ejemplo:

```text
(taza_1, encima_de, mesa_1)
```

donde:

- `taza_1` es el sujeto;
- `encima_de` es el predicado;
- `mesa_1` es el objeto de la relación.

Otros ejemplos:

```text
(mesa_1, está_en, cocina)
(persona_1, quiere, taza_1)
(robot, puede_agarrar, taza_1)
(taza_1, es_un, recipiente)
```

Las triples permiten representar conocimiento de forma legible, modular y fácil de consultar.

### 4.5.7. Qué representa un vértice

Un vértice puede representar:

- un objeto físico;
- un lugar;
- una persona;
- un robot;
- una clase;
- una categoría;
- una acción;
- una capacidad;
- un estado;
- una observación;
- una misión;
- un concepto abstracto.

Ejemplos de objetos:

```text
taza_1
mesa_1
botella_2
puerta_1
```

Ejemplos de lugares:

```text
cocina
salón
zona_de_carga
estantería_A
```

Ejemplos de agentes:

```text
robot_1
persona_1
operador
```

Ejemplos de clases:

```text
Taza
Recipiente
Mueble
Habitación
RobotMóvil
```

### 4.5.8. Qué representa una arista

Una arista representa una relación entre dos entidades.

Puede expresar:

- posición relativa;
- pertenencia;
- contención;
- proximidad;
- conexión;
- clasificación;
- composición;
- propiedad;
- capacidad;
- intención;
- posesión;
- interacción;
- dependencia;
- observación;
- causalidad.

Ejemplos:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
robot_1 ──observa──> taza_1
persona_1 ──quiere──> taza_1
taza_1 ──pertenece_a──> persona_1
robot_1 ──puede_agarrar──> taza_1
```

El nombre de la relación debe ser preciso y mantener una dirección consistente.

### 4.5.9. Grafo dirigido, etiquetado y posiblemente múltiple

Las relaciones semánticas suelen ser dirigidas.

```text
taza_1 ──encima_de──> mesa_1
```

no significa lo mismo que:

```text
mesa_1 ──encima_de──> taza_1
```

Además, dos entidades pueden mantener varias relaciones simultáneas:

```text
taza_1 ──encima_de──> mesa_1
taza_1 ──está_en──> cocina
taza_1 ──cerca_de──> robot_1
```

Por ello, un modelo práctico puede utilizar un multigrafo dirigido:

```python
nx.MultiDiGraph()
```

Esto permite almacenar varias aristas con etiquetas distintas entre el mismo par de vértices.

### 4.5.10. Clases e instancias

Una **clase** describe un tipo general:

```text
Taza
Mesa
Habitación
Persona
Robot
```

Una **instancia** representa una entidad concreta:

```text
taza_1
mesa_cocina
cocina
persona_ana
robot_asistente
```

La relación `es_un` conecta una instancia con su clase:

```text
taza_1 ──es_un──> Taza
mesa_cocina ──es_un──> Mesa
robot_asistente ──es_un──> Robot
```

Esta distinción permite preguntar:

```text
¿Qué entidades son tazas?
¿Qué objetos pertenecen a la clase Recipiente?
¿Qué robots tienen capacidad de manipulación?
```

### 4.5.11. Jerarquías semánticas

Las clases pueden organizarse mediante relaciones de especialización.

```text
Taza ──subclase_de──> Recipiente
Recipiente ──subclase_de──> Objeto
Mesa ──subclase_de──> Mueble
Mueble ──subclase_de──> Objeto
```

Si:

```text
taza_1 ──es_un──> Taza
Taza ──subclase_de──> Recipiente
```

puede inferirse:

```text
taza_1 ──es_un──> Recipiente
```

La jerarquía evita repetir manualmente todas las categorías generales.

### 4.5.12. Relaciones de composición

Las relaciones de composición describen que una entidad forma parte de otra.

```text
asa_taza_1 ──parte_de──> taza_1
cajón_1 ──parte_de──> mesa_1
rueda_izquierda ──parte_de──> robot_1
```

Debe distinguirse entre:

- `parte_de`;
- `contenido_en`;
- `encima_de`;
- `pertenece_a`.

Por ejemplo, una taza sobre una mesa no forma parte de la mesa.

### 4.5.13. Relaciones espaciales

Las relaciones espaciales expresan la posición cualitativa entre entidades:

```text
encima_de
debajo_de
dentro_de
fuera_de
delante_de
detrás_de
a_la_izquierda_de
a_la_derecha_de
cerca_de
lejos_de
junto_a
```

Estas relaciones pueden obtenerse a partir de medidas geométricas.

Por ejemplo:

```text
z_taza > z_mesa
distancia(taza, mesa) < umbral
```

puede producir:

```text
taza_1 ──encima_de──> mesa_1
```

La relación semántica resume una condición geométrica más compleja.

### 4.5.14. Contención y soporte

En robótica doméstica son especialmente útiles:

```text
está_en
dentro_de
encima_de
soportado_por
```

Ejemplo:

```text
taza_1 ──encima_de──> mesa_1
mesa_1 ──está_en──> cocina
```

A partir de ambas relaciones puede deducirse que la taza está en la cocina, siempre que la regla utilizada sea válida para ese modelo.

No todas las relaciones espaciales deben propagarse automáticamente. Por ejemplo, que una cuchara esté cerca de una taza y la taza esté cerca de una mesa no garantiza que la cuchara esté cerca de la mesa bajo cualquier umbral.

### 4.5.15. Relaciones funcionales

Las relaciones funcionales indican para qué sirve una entidad o qué acciones admite.

```text
taza_1 ──puede_contener──> líquido
mesa_1 ──puede_soportar──> objeto
puerta_1 ──puede_abrirse_con──> manilla
```

También pueden vincular agentes y objetos:

```text
robot_1 ──puede_agarrar──> taza_1
robot_1 ──puede_empujar──> caja_1
persona_1 ──puede_utilizar──> taza_1
```

Estas relaciones resultan útiles para seleccionar acciones durante la planificación.

### 4.5.16. Agentes, deseos e intenciones

El grafo puede representar relaciones sociales o de intención:

```text
persona_1 ──quiere──> taza_1
persona_1 ──se_encuentra_en──> salón
robot_1 ──asiste_a──> persona_1
```

Una misión podría derivarse de estas relaciones:

```text
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
```

Por tanto:

```text
robot_1 debe entregar taza_1 a persona_1
```

La última afirmación no debe añadirse sin una regla o un planificador que justifique la decisión.

### 4.5.17. Atributos y relaciones

No toda información necesita convertirse en una arista.

Un atributo puede almacenarse dentro del vértice:

```python
{
    "color": "rojo",
    "material": "cerámica",
    "confianza": 0.94,
}
```

Una relación conecta entidades:

```text
taza_1 ──encima_de──> mesa_1
```

Una regla práctica:

- utilizar atributos para valores simples;
- utilizar aristas cuando el valor sea otra entidad relevante;
- utilizar un vértice adicional cuando el valor necesite identidad, relaciones o metadatos propios.

Por ejemplo, `color="rojo"` puede ser un atributo. Sin embargo, si se desea razonar sobre colores, `Rojo` puede modelarse como una entidad.

### 4.5.18. Identidad persistente de los objetos

El robot puede observar una taza en distintos instantes.

Las detecciones:

```text
detección_17
detección_25
detección_31
```

podrían corresponder al mismo objeto físico:

```text
taza_1
```

El sistema necesita resolver la asociación de identidad mediante:

- posición;
- apariencia;
- clase;
- tamaño;
- color;
- descriptor visual;
- historial de movimiento;
- contexto.

Sin identidad persistente, el grafo acumularía duplicados y produciría razonamientos incorrectos.

### 4.5.19. De la percepción al grafo

Una posible cadena de procesamiento es:

```text
Cámara o sensor
        ↓
Detección
        ↓
Clasificación
        ↓
Estimación de pose
        ↓
Asociación con una entidad existente
        ↓
Actualización del grafo
```

Por ejemplo, OpenCV o un detector de objetos puede producir:

```text
clase = taza
confianza = 0.94
caja = (...)
posición = (...)
```

El módulo semántico transforma esa observación en:

```text
taza_1 ──es_un──> Taza
taza_1 ──encima_de──> mesa_1
taza_1 ──observada_por──> cámara_frontal
```

### 4.5.20. Incertidumbre y confianza

La percepción no es perfecta.

Una relación puede almacenar:

```python
{
    "confidence": 0.82,
    "source": "camera_front",
    "timestamp": 125.4,
}
```

Ejemplo:

```text
taza_1 ──encima_de [confianza=0.82]──> mesa_1
```

El robot puede utilizar umbrales:

```text
confianza alta: utilizar directamente
confianza media: solicitar una nueva observación
confianza baja: no activar una tarea crítica
```

La confianza no sustituye a la validación física cuando la seguridad es importante.

### 4.5.21. Procedencia del conocimiento

Un hecho puede proceder de:

- una cámara;
- un lidar;
- una base de datos;
- una persona;
- otro robot;
- una regla de inferencia;
- un planificador;
- una observación anterior.

Conviene almacenar la procedencia:

```text
fuente
instante
sensor
algoritmo
versión
nivel de confianza
```

Dos fuentes pueden discrepar:

```text
cámara: taza_1 está sobre mesa_1
persona: taza_1 está dentro del armario
```

El sistema debe decidir cuál es más reciente o fiable.

### 4.5.22. Actualización del grafo

El entorno cambia:

- un objeto se mueve;
- una puerta se abre;
- una persona cambia de habitación;
- una taza se introduce en un armario;
- el robot agarra un objeto;
- una observación anterior deja de ser válida.

La actualización debe:

1. localizar la entidad;
2. comprobar si ya existe;
3. retirar o invalidar relaciones incompatibles;
4. añadir nuevas relaciones;
5. actualizar atributos;
6. conservar el historial si es necesario;
7. registrar la fuente y el instante.

Ejemplo:

```text
Antes:
taza_1 ──encima_de──> mesa_1

Después del agarre:
robot_1 ──sostiene──> taza_1
```

La relación anterior debería eliminarse o marcarse como pasada.

### 4.5.23. Conocimiento temporal

Un hecho puede ser verdadero solo durante un intervalo.

```text
taza_1 está_encima_de mesa_1 desde t=10 hasta t=42
robot_1 sostiene taza_1 desde t=42
```

Puede almacenarse:

- instante de creación;
- instante de última observación;
- intervalo de validez;
- estado actual o histórico;
- caducidad.

Esto permite responder:

```text
¿Dónde estaba la taza antes de que el robot la agarrara?
¿Cuándo se observó por última vez?
¿Qué relaciones siguen vigentes?
```

### 4.5.24. Mundo abierto y mundo cerrado

En una interpretación de **mundo cerrado**, lo que no aparece en el grafo se considera falso.

```text
No existe la relación robot_1 puede_agarrar caja_1
→ el robot no puede agarrarla
```

En una interpretación de **mundo abierto**, la ausencia significa que no se conoce la respuesta.

```text
No existe la relación
→ puede ser falso o simplemente desconocido
```

Los grafos de conocimiento suelen beneficiarse de distinguir:

```text
verdadero
falso
desconocido
```

Esta diferencia es importante cuando la percepción es incompleta.

### 4.5.25. Consultas sobre el grafo

Una consulta busca entidades o patrones.

Ejemplos:

```text
¿Qué objetos están en la cocina?
¿Qué objetos quiere la persona?
¿Qué objetos puede agarrar el robot?
¿Qué recipientes están sobre una mesa?
```

Una consulta puede convertirse en una búsqueda de patrones:

```text
?objeto ──está_en──> cocina
```

o:

```text
persona_1 ──quiere──> ?objeto
robot_1 ──puede_agarrar──> ?objeto
```

La segunda consulta busca objetos que la persona quiere y que el robot puede agarrar.

### 4.5.26. Vecindad semántica

Los vecinos de un vértice describen su contexto inmediato.

Para `taza_1` podrían aparecer:

```text
Taza
mesa_1
cocina
persona_1
robot_1
cerámica
```

Cada vecino puede estar conectado mediante una relación distinta.

La vecindad permite construir una descripción:

> `taza_1` es una taza de cerámica, está sobre `mesa_1`, se encuentra en la cocina, es deseada por `persona_1` y puede ser agarrada por `robot_1`.

### 4.5.27. Caminos semánticos

Un camino conecta hechos relacionados.

Ejemplo:

```text
robot_1
  ──está_en──> salón
  <──está_en── persona_1
  ──quiere──> taza_1
  ──encima_de──> mesa_1
  ──está_en──> cocina
```

Los caminos permiten responder preguntas indirectas:

```text
¿En qué habitación está el objeto que quiere la persona?
```

No todos los caminos tienen el mismo significado. Las etiquetas deben considerarse durante la consulta.

### 4.5.28. Inferencia

La inferencia añade conocimiento derivado a partir de hechos existentes.

Ejemplo:

```text
taza_1 encima_de mesa_1
mesa_1 está_en cocina
```

Regla:

```text
si X está encima de Y
y Y está en Z
entonces X está en Z
```

Resultado:

```text
taza_1 está_en cocina
```

El hecho derivado debe distinguirse de una observación directa y registrar qué regla lo produjo.

### 4.5.29. Relaciones transitivas y no transitivas

Una relación transitiva cumple:

\[
aRb \land bRc \Rightarrow aRc
\]

Ejemplo aproximado:

```text
asa_1 parte_de taza_1
taza_1 parte_de conjunto_1
```

Puede inferirse:

```text
asa_1 parte_de conjunto_1
```

Sin embargo, `cerca_de` no suele ser transitiva:

```text
A cerca_de B
B cerca_de C
```

no garantiza:

```text
A cerca_de C
```

Las reglas deben definirse según el significado real de cada relación.

### 4.5.30. Reglas semánticas

Una regla puede escribirse como:

```text
condiciones → conclusión
```

Ejemplo:

```text
X es_un Taza
Taza subclase_de Recipiente
→ X es_un Recipiente
```

Otro ejemplo:

```text
persona P quiere objeto O
robot R puede_agarrar O
O está_en lugar L
→ crear objetivo entregar(O, P)
```

La segunda regla mezcla conocimiento y planificación. Debe utilizarse con comprobaciones adicionales de seguridad, disponibilidad y permisos.

### 4.5.31. Consistencia del conocimiento

Un grafo puede contener contradicciones:

```text
taza_1 está_en cocina
taza_1 está_en dormitorio
```

Esto puede ser posible si:

- las observaciones tienen instantes distintos;
- una relación está desactualizada;
- existen dos fuentes;
- el objeto se encuentra en una zona compartida;
- la identidad se ha asociado incorrectamente.

La validación debe comprobar:

- relaciones incompatibles;
- clases contradictorias;
- duplicados;
- ciclos semánticos no permitidos;
- entidades sin identificador;
- referencias a entidades inexistentes;
- hechos caducados;
- valores fuera de rango.

### 4.5.32. Relación con la planificación de tareas

El grafo de conocimiento describe el mundo. El grafo de tareas describe qué debe hacer el robot.

Ejemplo:

```text
Conocimiento:
persona_1 quiere taza_1
taza_1 está en cocina
robot_1 puede agarrar taza_1
persona_1 está en salón
```

El planificador puede generar:

```text
ir a cocina
detectar taza_1
acercarse
agarrar taza_1
ir a salón
entregar taza_1
```

La planificación utiliza el conocimiento para:

- seleccionar objetivos;
- comprobar precondiciones;
- elegir objetos;
- localizar lugares;
- determinar capacidades;
- verificar resultados.

### 4.5.33. Ejemplo de robot doméstico

Supongamos un entorno con:

```text
robot_1
persona_1
taza_1
mesa_cocina
cocina
salón
```

Relaciones iniciales:

```text
taza_1 es_un Taza
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
persona_1 está_en salón
persona_1 quiere taza_1
robot_1 puede_agarrar taza_1
```

Consulta:

```text
¿Qué objeto quiere persona_1?
```

Resultado:

```text
taza_1
```

Consulta:

```text
¿Dónde se encuentra taza_1?
```

Razonamiento:

```text
taza_1 encima_de mesa_cocina
mesa_cocina está_en cocina
```

Resultado:

```text
cocina
```

Este conocimiento puede activar una misión de recogida y entrega.

### 4.5.34. Anclaje o grounding

Una entidad simbólica debe estar conectada con el mundo físico.

```text
taza_1
```

no debe ser solo una palabra. Debe relacionarse con:

- una detección;
- una pose;
- un marco de referencia;
- una geometría;
- un identificador de seguimiento;
- una nube de puntos;
- una región de imagen.

Ejemplo:

```text
taza_1 ──tiene_pose──> pose_84
taza_1 ──observada_en──> detección_251
```

El anclaje permite que una consulta semántica termine en una acción física.

### 4.5.35. Lenguaje natural y grafos semánticos

Una instrucción humana puede transformarse en relaciones y objetivos.

Frase:

```text
Tráeme la taza roja de la cocina.
```

Información extraída:

```text
tipo = taza
color = rojo
lugar = cocina
acción = traer
destinatario = persona que habla
```

Consulta al grafo:

```text
?objeto es_un Taza
?objeto color rojo
?objeto está_en cocina
```

Después se crea una misión para el objeto que satisfaga el patrón.

El sistema debe manejar ambigüedades:

```text
hay dos tazas rojas
la taza no se ha observado recientemente
el objeto no puede agarrarse
```

### 4.5.36. Relación con OpenCV y percepción

OpenCV y otros sistemas de visión pueden proporcionar:

- detecciones;
- contornos;
- descriptores;
- seguimiento;
- estimación de pose;
- segmentación;
- relaciones geométricas.

El grafo semántico añade contexto:

```text
detección visual
        ↓
entidad persistente
        ↓
clase y propiedades
        ↓
relaciones con lugares y objetos
        ↓
uso en consultas y planificación
```

La percepción responde «qué se ha observado». El grafo intenta mantener «qué se sabe actualmente».

### 4.5.37. Mapas semánticos

Un mapa semántico combina geometría y significado.

Puede contener:

```text
cocina
salón
puerta
mesa
taza
zona transitable
zona de manipulación
```

Las relaciones topológicas pueden coexistir con las semánticas:

```text
cocina conectada_con pasillo
pasillo conectado_con salón
mesa_cocina está_en cocina
taza_1 encima_de mesa_cocina
```

El robot puede preguntar:

```text
¿Cómo llegar a la habitación que contiene la taza?
```

La consulta semántica encuentra la habitación y el grafo de navegación calcula el camino.

### 4.5.38. Integración futura con ROS 2

Una arquitectura futura podría separar:

```text
Nodos de percepción
        ↓
Gestor del grafo de conocimiento
        ↓
Servicio de consultas
        ↓
Planificador de tareas
        ↓
ROS 2 Actions y controladores
```

Los nodos de percepción publicarían observaciones. El gestor:

- asociaría identidades;
- actualizaría entidades;
- añadiría relaciones;
- retiraría hechos caducados;
- respondería consultas.

El planificador utilizaría el grafo sin necesitar conocer todos los detalles internos de los sensores.

### 4.5.39. RDF, OWL y SPARQL

En sistemas semánticos más formales pueden utilizarse tecnologías como:

- RDF para representar triples;
- OWL para definir ontologías y restricciones;
- SPARQL para consultar patrones.

La idea básica sigue siendo:

```text
sujeto ──predicado──> objeto
```

Para este temario no es necesario implementar inicialmente un sistema completo de web semántica. Un grafo de NetworkX permite explicar los conceptos fundamentales de forma visual y accesible.

### 4.5.40. Grafos de propiedades

Un grafo de propiedades almacena:

- atributos en los vértices;
- atributos en las aristas;
- etiquetas de tipo;
- relaciones dirigidas.

Ejemplo conceptual:

```python
grafo.add_node(
    "taza_1",
    tipo="objeto",
    clase="Taza",
    color="rojo",
)

grafo.add_edge(
    "taza_1",
    "mesa_1",
    relacion="encima_de",
    confianza=0.92,
)
```

Este modelo resulta natural para un ejemplo educativo en Python.

### 4.5.41. Representaciones aprendidas

En aplicaciones avanzadas, los vértices y relaciones pueden transformarse en vectores numéricos.

Estas representaciones pueden utilizarse para:

- recomendar relaciones probables;
- detectar entidades similares;
- completar enlaces ausentes;
- clasificar objetos;
- recuperar información aproximada.

Sin embargo, una predicción aprendida no debe confundirse con un hecho observado. Debe conservar:

- puntuación;
- procedencia;
- modelo utilizado;
- estado de validación.

### 4.5.42. Errores comunes

#### Confundir detecciones con objetos persistentes

Varias detecciones pueden pertenecer a la misma entidad.

#### Utilizar nombres ambiguos

`taza` no identifica una taza concreta. Es preferible `taza_1`.

#### No etiquetar las aristas

Una flecha sin relación semántica no explica qué significa.

#### Mezclar clases e instancias

`Taza` y `taza_1` cumplen funciones distintas.

#### Convertir todo en atributos

Las entidades relacionadas deberían conectarse mediante aristas.

#### Convertir todo en vértices

Los valores simples pueden almacenarse como atributos.

#### Ignorar el tiempo

Una relación antigua puede dejar de ser válida.

#### Ignorar la confianza

La percepción puede producir falsos positivos.

#### Aplicar inferencias no válidas

No todas las relaciones son transitivas.

#### No registrar la procedencia

Sin fuente no puede resolverse qué observación es más fiable.

#### No eliminar relaciones incompatibles

Un objeto movido no debe permanecer simultáneamente en su ubicación anterior.

#### Confundir ausencia con falsedad

En un mundo abierto, lo desconocido no es necesariamente falso.

### 4.5.43. Criterios para construir un buen grafo semántico

Un grafo útil debería cumplir:

1. **identidad estable:** cada entidad tiene un identificador persistente;
2. **tipos claros:** objetos, lugares, agentes y clases se distinguen;
3. **relaciones etiquetadas:** cada arista expresa un significado concreto;
4. **dirección consistente:** las relaciones se utilizan siempre con el mismo sentido;
5. **atributos adecuados:** los valores simples no complican innecesariamente el grafo;
6. **procedencia registrada:** cada hecho indica de dónde procede;
7. **tiempo explícito:** puede determinarse si un hecho sigue vigente;
8. **confianza disponible:** las observaciones inciertas se diferencian;
9. **actualización controlada:** se retiran o invalidan hechos antiguos;
10. **reglas justificadas:** las inferencias respetan el significado de las relaciones;
11. **consultas útiles:** el grafo responde preguntas relevantes para el robot;
12. **conexión con el mundo:** las entidades simbólicas se vinculan con poses y observaciones;
13. **separación de responsabilidades:** percepción, conocimiento, planificación y control no se mezclan;
14. **validación estructural:** se detectan duplicados, referencias rotas y contradicciones.

### 4.5.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un grafo semántico?
2. ¿Qué representa una arista etiquetada?
3. ¿Qué es una triple sujeto–predicado–objeto?
4. ¿Qué diferencia existe entre una clase y una instancia?
5. ¿Cuándo conviene utilizar un atributo?
6. ¿Cuándo conviene utilizar una relación?
7. ¿Por qué es importante mantener la identidad persistente?
8. ¿Qué información puede almacenar la confianza?
9. ¿Qué significa la procedencia de un hecho?
10. ¿Por qué deben almacenarse marcas temporales?
11. ¿Qué diferencia existe entre mundo abierto y mundo cerrado?
12. ¿Cómo puede consultarse qué objetos están en una habitación?
13. ¿Qué es una inferencia?
14. ¿Por qué `cerca_de` no debería considerarse transitiva?
15. ¿Cómo se conecta el grafo de conocimiento con la planificación de tareas?
16. ¿Qué aporta un mapa semántico respecto a un mapa exclusivamente métrico?
17. ¿Cómo puede una detección de OpenCV terminar convertida en una entidad?
18. ¿Qué problemas aparecen cuando dos sensores proporcionan hechos contradictorios?

---

### 4.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_grafo_conocimiento_robot.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/05_grafo_conocimiento_robot.py)

El script construye un grafo de conocimiento para un robot doméstico mediante un `nx.MultiDiGraph`.

Se utiliza un multigrafo dirigido porque dos entidades pueden mantener varias relaciones distintas al mismo tiempo. Por ejemplo, el robot puede observar una taza, tener capacidad para agarrarla y, después de ejecutar una acción, sostenerla:

```text
robot_1 ──observa──> taza_1
robot_1 ──puede_agarrar──> taza_1
robot_1 ──sostiene──> taza_1
```

El grafo diferencia cuatro tipos de entidades:

```text
objeto
lugar
agente
clase
```

También diferencia cuatro procedencias lógicas de los hechos:

```text
declarado
observado
inferido
acción
```

Cada relación almacena:

- la etiqueta semántica;
- el tipo de hecho;
- la confianza;
- la fuente;
- el instante;
- si continúa activa;
- la regla que la produjo, cuando se trata de una inferencia;
- las aristas que sirvieron de soporte para esa inferencia.

Las entidades y relaciones iniciales se describen en las estructuras `ENTITIES`, `CLASS_RELATIONS` e `INSTANCE_RELATIONS`. Las funciones siguientes son las responsables de construir, consultar, inferir, actualizar y validar el grafo.

#### Añadir una entidad

`anadir_entidad()` comprueba que cada entidad tenga un identificador válido, que no exista previamente y que su tipo pertenezca al conjunto admitido.

```python
def anadir_entidad(graph, identifier, attributes):
    """Añade una entidad validando su identificador y su tipo."""

    if not isinstance(identifier, str) or not identifier.strip():
        raise ValueError("Cada entidad debe tener un identificador no vacío.")

    if identifier in graph:
        raise ValueError(f"La entidad {identifier} ya existe.")

    entity_type = attributes.get("entity_type")
    valid_types = {
        ENTITY_OBJECT,
        ENTITY_PLACE,
        ENTITY_AGENT,
        ENTITY_CLASS,
    }

    if entity_type not in valid_types:
        raise ValueError(
            f"Tipo desconocido para {identifier}: {entity_type}"
        )

    node_attributes = dict(attributes)
    node_attributes.setdefault("label", identifier)
    graph.add_node(identifier, **node_attributes)
```

Esta validación evita:

- identificadores vacíos;
- entidades duplicadas;
- tipos desconocidos;
- nodos sin una etiqueta visual.

#### Añadir una relación semántica

`anadir_relacion()` añade una arista dirigida con todos sus metadatos.

```python
def anadir_relacion(
    graph,
    origin,
    destination,
    relation,
    *,
    fact_type=FACT_DECLARED,
    confidence=1.0,
    source="conocimiento_inicial",
    timestamp=0,
    active=True,
    rule=None,
    support_edges=None,
):
    """Añade una relación semántica con procedencia y estado explícitos."""

    if origin not in graph or destination not in graph:
        raise ValueError(
            f"La relación {origin}→{destination} referencia una entidad ausente."
        )

    if not relation:
        raise ValueError("Toda relación debe tener una etiqueta semántica.")

    if not 0.0 <= confidence <= 1.0:
        raise ValueError("La confianza debe pertenecer al intervalo [0, 1].")

    key = relation
    suffix = 2

    while graph.has_edge(origin, destination, key=key):
        key = f"{relation}_{suffix}"
        suffix += 1

    graph.add_edge(
        origin,
        destination,
        key=key,
        relation=relation,
        fact_type=fact_type,
        confidence=float(confidence),
        source=source,
        timestamp=timestamp,
        active=bool(active),
        rule=rule,
        support_edges=list(support_edges or []),
    )

    return origin, destination, key
```

La clave de la arista parte del nombre de la relación. Si ya existe otra relación con la misma clave entre las mismas entidades, se crea una nueva clave añadiendo un sufijo.

Esto permite conservar varias relaciones sin sobrescribirlas.

#### Recorrer relaciones mediante patrones

`iterar_relaciones()` permite filtrar las aristas por:

- origen;
- destino;
- nombre de la relación;
- estado activo o inactivo.

```python
def iterar_relaciones(
    graph,
    *,
    origin=None,
    destination=None,
    relation=None,
    active=None,
):
    """Itera sobre relaciones que cumplen un patrón de búsqueda."""

    for u, v, key, data in graph.edges(keys=True, data=True):
        if origin is not None and u != origin:
            continue
        if destination is not None and v != destination:
            continue
        if relation is not None and data.get("relation") != relation:
            continue
        if active is not None and data.get("active", True) != active:
            continue

        yield u, v, key, data
```

Esta función actúa como base común para las consultas y las reglas de inferencia.

#### Comprobar una relación activa

```python
def existe_relacion_activa(graph, origin, destination, relation):
    """Comprueba si existe una relación activa concreta."""

    return any(
        True
        for _ in iterar_relaciones(
            graph,
            origin=origin,
            destination=destination,
            relation=relation,
            active=True,
        )
    )
```

La función devuelve `True` cuando existe al menos una relación activa que coincide con el patrón solicitado.

Se utiliza, entre otras cosas, para evitar inferencias duplicadas.

#### Crear el grafo de conocimiento

`crear_grafo_conocimiento()` crea el `MultiDiGraph`, añade las entidades, incorpora las relaciones entre clases, conecta las instancias con sus clases y registra los hechos de la escena doméstica.

```python
def crear_grafo_conocimiento():
    """Crea el grafo semántico inicial de un robot doméstico."""

    graph = nx.MultiDiGraph()
    graph.graph["name"] = "Conocimiento doméstico del robot"
    graph.graph["current_time"] = 12

    for identifier, attributes in ENTITIES.items():
        anadir_entidad(graph, identifier, attributes)

    for origin, destination, relation in CLASS_RELATIONS:
        anadir_relacion(
            graph,
            origin,
            destination,
            relation,
            fact_type=FACT_DECLARED,
            source="ontologia_domestica",
        )

    for origin, destination, relation in INSTANCE_RELATIONS:
        anadir_relacion(
            graph,
            origin,
            destination,
            relation,
            fact_type=FACT_DECLARED,
            source="registro_de_entidades",
        )

    anadir_relacion(
        graph,
        "robot_1",
        "taza_1",
        "observa",
        fact_type=FACT_OBSERVED,
        confidence=0.94,
        source="camara_frontal",
        timestamp=12,
    )
    anadir_relacion(
        graph,
        "taza_1",
        "mesa_1",
        "encima_de",
        fact_type=FACT_OBSERVED,
        confidence=0.92,
        source="percepcion_3d",
        timestamp=12,
    )
    anadir_relacion(
        graph,
        "mesa_1",
        "cocina",
        "esta_en",
        fact_type=FACT_DECLARED,
        source="mapa_semantico",
        timestamp=1,
    )
    anadir_relacion(
        graph,
        "persona_1",
        "salon",
        "esta_en",
        fact_type=FACT_OBSERVED,
        confidence=0.97,
        source="camara_salon",
        timestamp=11,
    )
    anadir_relacion(
        graph,
        "persona_1",
        "taza_1",
        "quiere",
        fact_type=FACT_DECLARED,
        source="instruccion_usuario",
        timestamp=10,
    )
    anadir_relacion(
        graph,
        "robot_1",
        "taza_1",
        "puede_agarrar",
        fact_type=FACT_DECLARED,
        source="modelo_capacidades",
        timestamp=0,
    )
    anadir_relacion(
        graph,
        "robot_1",
        "persona_1",
        "asiste_a",
        fact_type=FACT_DECLARED,
        source="configuracion_mision",
        timestamp=0,
    )

    return graph
```

Entre los hechos iniciales aparecen:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
taza_1 encima_de mesa_1
mesa_1 esta_en cocina
persona_1 quiere taza_1
robot_1 puede_agarrar taza_1
robot_1 observa taza_1
robot_1 asiste_a persona_1
```

El grafo registra también la procedencia de cada hecho. Por ejemplo:

- la observación de la taza procede de `camara_frontal`;
- la relación espacial con la mesa procede de `percepcion_3d`;
- la ubicación de la mesa procede de `mapa_semantico`;
- el deseo de la persona procede de `instruccion_usuario`;
- la capacidad de agarre procede de `modelo_capacidades`.

#### Validar el grafo semántico

Antes y después de modificar el conocimiento se utiliza `validar_grafo_semantico()`.

```python
def validar_grafo_semantico(graph):
    """Valida la estructura, atributos y procedencia de todo el grafo."""

    if not isinstance(graph, nx.MultiDiGraph):
        raise TypeError("El ejemplo debe utilizar nx.MultiDiGraph.")

    valid_types = {
        ENTITY_OBJECT,
        ENTITY_PLACE,
        ENTITY_AGENT,
        ENTITY_CLASS,
    }
    valid_fact_types = {
        FACT_DECLARED,
        FACT_OBSERVED,
        FACT_INFERRED,
        FACT_ACTION,
    }

    for node, data in graph.nodes(data=True):
        if data.get("entity_type") not in valid_types:
            raise ValueError(f"La entidad {node} tiene un tipo inválido.")
        if not data.get("label"):
            raise ValueError(f"La entidad {node} no tiene etiqueta visual.")

    for u, v, key, data in graph.edges(keys=True, data=True):
        if u not in graph or v not in graph:
            raise ValueError(f"La arista {u}→{v} contiene referencias rotas.")
        if not data.get("relation"):
            raise ValueError(f"La arista {u}→{v} no tiene relación semántica.")
        if data.get("fact_type") not in valid_fact_types:
            raise ValueError(f"Tipo de hecho inválido en {u}→{v}.")
        if not 0.0 <= data.get("confidence", -1.0) <= 1.0:
            raise ValueError(f"Confianza inválida en {u}→{v}.")
        if not isinstance(data.get("active"), bool):
            raise ValueError(f"El estado de {u}→{v} debe ser booleano.")
        if not data.get("source"):
            raise ValueError(f"La relación {u}→{v} no declara procedencia.")

    if not nx.is_weakly_connected(nx.DiGraph(graph)):
        raise ValueError("El grafo semántico debe formar un conjunto conectado.")

    return {
        "entities": graph.number_of_nodes(),
        "relations": graph.number_of_edges(),
        "classes": sum(
            data.get("entity_type") == ENTITY_CLASS
            for _, data in graph.nodes(data=True)
        ),
        "instances": sum(
            data.get("entity_type") != ENTITY_CLASS
            for _, data in graph.nodes(data=True)
        ),
    }
```

La función comprueba:

- que se utiliza un `nx.MultiDiGraph`;
- que todos los nodos tienen un tipo válido;
- que todas las entidades tienen una etiqueta;
- que todas las aristas tienen una relación semántica;
- que el tipo de hecho es conocido;
- que la confianza pertenece al intervalo `[0, 1]`;
- que el estado activo es booleano;
- que cada relación declara su procedencia;
- que el grafo forma un conjunto débilmente conectado.

También calcula:

```text
número de entidades
número de relaciones
número de clases
número de instancias
```

#### Inferir la ubicación de un objeto

La primera regla de inferencia es espacial:

```text
encima_de(X, Y) ∧ esta_en(Y, Z)
→ esta_en(X, Z)
```

La implementa `inferir_ubicaciones()`.

```python
def inferir_ubicaciones(graph):
    """Aplica una regla espacial: encima_de(X,Y) y esta_en(Y,Z)."""

    inferences = []
    above_edges = list(
        iterar_relaciones(graph, relation="encima_de", active=True)
    )

    for x, y, above_key, _ in above_edges:
        for _, z, location_key, _ in iterar_relaciones(
            graph,
            origin=y,
            relation="esta_en",
            active=True,
        ):
            if existe_relacion_activa(graph, x, z, "esta_en"):
                continue

            edge = anadir_relacion(
                graph,
                x,
                z,
                "esta_en",
                fact_type=FACT_INFERRED,
                confidence=0.88,
                source="motor_de_inferencia",
                timestamp=graph.graph["current_time"],
                rule="encima_de(X,Y) ∧ esta_en(Y,Z) → esta_en(X,Z)",
                support_edges=[
                    (x, y, above_key),
                    (y, z, location_key),
                ],
            )
            inferences.append(edge)

    return inferences
```

A partir de:

```text
taza_1 encima_de mesa_1
mesa_1 esta_en cocina
```

se añade:

```text
taza_1 esta_en cocina
```

La nueva relación se marca como `inferido` y conserva las dos aristas que justifican la conclusión.

#### Inferir clases generales

La segunda regla utiliza la jerarquía taxonómica:

```text
es_un(X, A) ∧ subclase_de(A, B)
→ es_un(X, B)
```

```python
def inferir_clases_generales(graph):
    """Infere una clase superior a partir de es_un y subclase_de."""

    inferences = []
    instance_edges = list(
        iterar_relaciones(graph, relation="es_un", active=True)
    )

    for entity, direct_class, instance_key, instance_data in instance_edges:
        if instance_data.get("fact_type") == FACT_INFERRED:
            continue

        for _, general_class, subclass_key, _ in iterar_relaciones(
            graph,
            origin=direct_class,
            relation="subclase_de",
            active=True,
        ):
            if existe_relacion_activa(
                graph,
                entity,
                general_class,
                "es_un",
            ):
                continue

            edge = anadir_relacion(
                graph,
                entity,
                general_class,
                "es_un",
                fact_type=FACT_INFERRED,
                confidence=1.0,
                source="motor_de_inferencia",
                timestamp=graph.graph["current_time"],
                rule="es_un(X,A) ∧ subclase_de(A,B) → es_un(X,B)",
                support_edges=[
                    (entity, direct_class, instance_key),
                    (direct_class, general_class, subclass_key),
                ],
            )
            inferences.append(edge)

    return inferences
```

Por ejemplo:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
```

permite inferir:

```text
taza_1 es_un Recipiente
```

La regla se aplica también a otras instancias y clases del grafo.

#### Obtener los destinos de una relación

```python
def objetivos_de_relacion(graph, origin, relation):
    """Obtiene los destinos activos de una relación desde un origen."""

    return {
        destination
        for _, destination, _, _ in iterar_relaciones(
            graph,
            origin=origin,
            relation=relation,
            active=True,
        )
    }
```

Esta función devuelve el conjunto de entidades conectadas desde un origen mediante una relación activa determinada.

Sirve como operación básica para construir consultas más legibles.

#### Consultar el objeto deseado

```python
def consultar_objeto_deseado(graph, person):
    """Consulta qué objetos quiere una persona."""

    return sorted(objetivos_de_relacion(graph, person, "quiere"))
```

La consulta busca el patrón:

```text
persona ──quiere──> objeto
```

Para `persona_1`, el resultado es:

```text
taza_1
```

#### Consultar objetos deseados y agarrables

```python
def consultar_objetos_deseados_y_agarrables(graph, person, robot):
    """Busca objetos que satisfacen simultáneamente dos relaciones."""

    desired = objetivos_de_relacion(graph, person, "quiere")
    grabbable = objetivos_de_relacion(graph, robot, "puede_agarrar")
    return sorted(desired & grabbable)
```

La función calcula la intersección entre:

```text
objetos que quiere la persona
```

y:

```text
objetos que puede agarrar el robot
```

El patrón consultado es:

```text
persona_1 ──quiere──────────> ?objeto
robot_1   ──puede_agarrar──> ?objeto
```

El resultado común es `taza_1`.

#### Consultar ubicaciones

```python
def consultar_ubicaciones(graph, entity):
    """Devuelve los lugares activos asociados mediante esta_en."""

    return sorted(objetivos_de_relacion(graph, entity, "esta_en"))
```

Esta consulta recupera los destinos activos de la relación `esta_en`.

Antes del agarre, la ubicación de `taza_1` es `cocina` gracias a la inferencia espacial.

#### Consultar quién sostiene un objeto

```python
def consultar_quien_sostiene(graph, object_id):
    """Consulta qué agentes mantienen una relación sostiene activa."""

    holders = {
        origin
        for origin, _, _, _ in iterar_relaciones(
            graph,
            destination=object_id,
            relation="sostiene",
            active=True,
        )
    }
    return sorted(holders)
```

La búsqueda se realiza en sentido inverso:

```text
?agente ──sostiene──> taza_1
```

Después de actualizar el grafo, el resultado es `robot_1`.

#### Proponer un objetivo para el planificador de tareas

`proponer_objetivo_entrega()` combina varias consultas semánticas.

```python
def proponer_objetivo_entrega(graph, person, robot):
    """Propone un objetivo simbólico a partir del conocimiento disponible."""

    candidates = consultar_objetos_deseados_y_agarrables(
        graph,
        person,
        robot,
    )

    if not candidates:
        return None

    object_id = candidates[0]
    object_locations = consultar_ubicaciones(graph, object_id)
    person_locations = consultar_ubicaciones(graph, person)

    if not object_locations or not person_locations:
        return None

    return {
        "action": "entregar",
        "object": object_id,
        "recipient": person,
        "origin": object_locations[0],
        "destination": person_locations[0],
        "text": (
            f"entregar {object_id} a {person} "
            f"({object_locations[0]} → {person_locations[0]})"
        ),
    }
```

Para proponer una entrega deben cumplirse estas condiciones:

1. la persona quiere un objeto;
2. el robot puede agarrarlo;
3. se conoce la ubicación del objeto;
4. se conoce la ubicación de la persona.

El resultado simbólico es:

```text
entregar taza_1 a persona_1 (cocina → salon)
```

Esta función no ejecuta la misión. Produce un objetivo que podría utilizar posteriormente el grafo de tareas estudiado en el apartado 4.4.

#### Desactivar relaciones antiguas

Cuando cambia el mundo, algunos hechos dejan de ser actuales.

```python
def desactivar_relaciones(graph, *, origin, relation, fact_type=None):
    """Desactiva hechos y devuelve sus identificadores."""

    deactivated = []

    for u, v, key, data in iterar_relaciones(
        graph,
        origin=origin,
        relation=relation,
        active=True,
    ):
        if fact_type is not None and data.get("fact_type") != fact_type:
            continue

        data["active"] = False
        data["invalidated_at"] = graph.graph["current_time"]
        deactivated.append((u, v, key))

    return deactivated
```

La función no elimina físicamente las aristas. Las marca como inactivas y almacena el instante en que fueron invalidadas.

De esta forma, el grafo puede conservar conocimiento histórico.

#### Actualizar el conocimiento después del agarre

```python
def actualizar_despues_del_agarre(graph, robot, object_id):
    """Actualiza el mundo cuando el robot pasa a sostener un objeto."""

    graph.graph["current_time"] = 20

    deactivated_support = desactivar_relaciones(
        graph,
        origin=object_id,
        relation="encima_de",
    )
    invalidated_inferences = desactivar_relaciones(
        graph,
        origin=object_id,
        relation="esta_en",
        fact_type=FACT_INFERRED,
    )

    added_edge = anadir_relacion(
        graph,
        robot,
        object_id,
        "sostiene",
        fact_type=FACT_ACTION,
        confidence=1.0,
        source="resultado_accion_agarrar",
        timestamp=graph.graph["current_time"],
    )

    return {
        "deactivated_support": deactivated_support,
        "invalidated_inferences": invalidated_inferences,
        "added_edge": added_edge,
    }
```

Cuando `robot_1` agarra `taza_1`, se realizan tres cambios:

```text
1. se desactiva:
   taza_1 encima_de mesa_1

2. se invalida:
   taza_1 esta_en cocina
   porque era una inferencia apoyada en la relación anterior

3. se añade:
   robot_1 sostiene taza_1
```

La nueva relación se registra como un hecho producido por una acción.

Esta actualización muestra que las inferencias deben revisarse cuando dejan de cumplirse sus premisas.

#### Calcular estadísticas

```python
def obtener_estadisticas(graph):
    """Calcula estadísticas finales separadas por estado y procedencia."""

    edges = list(graph.edges(keys=True, data=True))

    def count_fact(fact_type):
        return sum(
            data.get("fact_type") == fact_type
            for _, _, _, data in edges
        )

    active_count = sum(
        data.get("active", True)
        for _, _, _, data in edges
    )

    return {
        "entities": graph.number_of_nodes(),
        "relations_total": graph.number_of_edges(),
        "relations_active": active_count,
        "relations_inactive": graph.number_of_edges() - active_count,
        "observed": count_fact(FACT_OBSERVED),
        "declared": count_fact(FACT_DECLARED),
        "inferred": count_fact(FACT_INFERRED),
        "actions": count_fact(FACT_ACTION),
    }
```

La función separa las relaciones según su estado y procedencia lógica:

```text
relaciones totales
relaciones activas
relaciones inactivas
hechos observados
hechos declarados
hechos inferidos
hechos producidos por acciones
```

Los resultados finales de la demostración son:

| Resultado | Valor |
|---|---:|
| Entidades | 15 |
| Clases | 9 |
| Instancias | 6 |
| Relaciones totales | 25 |
| Relaciones activas | 23 |
| Relaciones históricas | 2 |
| Hechos inferidos | 5 |
| Objeto deseado | `taza_1` |
| Objeto deseado y agarrable | `taza_1` |
| Ubicación antes del agarre | `cocina` |
| Objetivo candidato | `entregar taza_1 a persona_1` |
| Agente que sostiene la taza al final | `robot_1` |

#### Validar las consultas y la actualización

```python
def validar_resultados(
    graph,
    desired,
    desired_and_grabbable,
    locations_before_grab,
    goal,
    update_result,
    holders,
):
    """Comprueba que consultas, inferencias y actualización sean coherentes."""

    if desired != ["taza_1"]:
        raise ValueError("persona_1 debe querer exactamente taza_1.")

    if desired_and_grabbable != ["taza_1"]:
        raise ValueError("taza_1 debe ser deseada y agarrable.")

    if locations_before_grab != ["cocina"]:
        raise ValueError("La ubicación inferida inicial debe ser cocina.")

    if goal is None or goal["object"] != "taza_1":
        raise ValueError("Debe proponerse la entrega de taza_1.")

    if not update_result["deactivated_support"]:
        raise ValueError("El agarre debe desactivar la relación encima_de.")

    if not update_result["invalidated_inferences"]:
        raise ValueError("Debe invalidarse la ubicación espacial inferida.")

    if holders != ["robot_1"]:
        raise ValueError("robot_1 debe sostener taza_1 al final.")

    if existe_relacion_activa(graph, "taza_1", "mesa_1", "encima_de"):
        raise ValueError("taza_1 ya no puede seguir encima de mesa_1.")

    if not existe_relacion_activa(graph, "robot_1", "taza_1", "sostiene"):
        raise ValueError("Debe existir la relación activa sostiene.")

    if not existe_relacion_activa(graph, "taza_1", "Recipiente", "es_un"):
        raise ValueError("Debe mantenerse la inferencia taxonómica.")
```

La validación final comprueba que:

- `persona_1` quiere exactamente `taza_1`;
- `taza_1` es deseada y agarrable;
- la ubicación inferida inicial es `cocina`;
- se propone la entrega de la taza;
- el agarre desactiva `encima_de`;
- la ubicación inferida deja de estar activa;
- `robot_1` sostiene la taza;
- la taza ya no sigue sobre la mesa;
- la inferencia taxonómica `taza_1 es_un Recipiente` continúa siendo válida.

---

### 4.5.46. Resultado visual

![Grafo de conocimiento de un robot doméstico](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/05_grafo_conocimiento_robot.png)

La imagen muestra el estado final del grafo de conocimiento después de que el robot haya agarrado la taza.

La visualización se divide en tres zonas principales.

#### Conocimiento de la escena

En este panel aparecen las entidades concretas del entorno:

```text
robot_1
persona_1
taza_1
mesa_1
cocina
salón
```

Las aristas representan relaciones como:

```text
observa
puede_agarrar
sostiene
quiere
asiste_a
esta_en
encima_de
```

La relación `robot_1 sostiene taza_1` representa el estado actual.

La relación `taza_1 encima_de mesa_1` se conserva como conocimiento histórico, pero aparece inactiva porque dejó de ser cierta después del agarre.

#### Clases e instancias

El panel taxonómico muestra la diferencia entre entidades concretas y clases generales.

Por ejemplo:

```text
taza_1 es_un Taza
Taza subclase_de Recipiente
Recipiente subclase_de Objeto
```

También se representa la inferencia:

```text
taza_1 es_un Recipiente
```

Los hechos inferidos se distinguen visualmente de las relaciones declaradas u observadas.

#### Consultas, inferencias y actualización

El panel informativo resume:

- las consultas realizadas;
- las respuestas obtenidas;
- las reglas de inferencia utilizadas;
- el objetivo candidato de entrega;
- la modificación producida por el agarre;
- el número de entidades y relaciones;
- las relaciones activas e históricas.

La imagen permite observar el ciclo completo del conocimiento:

```text
observación
→ representación semántica
→ consulta
→ inferencia
→ selección de un objetivo
→ acción
→ actualización del grafo
```

No se incluye un apartado de vídeo, ya que en este ejemplo la imagen estática permite mostrar simultáneamente la escena, la ontología, las consultas y el estado final del conocimiento.

---

### 4.5.47. Resumen rápido

- Un grafo semántico representa entidades y relaciones con significado.
- Los vértices pueden ser objetos, lugares, agentes, clases o conceptos.
- Las aristas dirigidas y etiquetadas expresan relaciones.
- Una relación puede escribirse como una triple sujeto–predicado–objeto.
- Las clases describen categorías y las instancias representan entidades concretas.
- Los atributos almacenan valores simples.
- Las aristas conectan entidades relevantes.
- La percepción crea observaciones que deben asociarse con identidades persistentes.
- La confianza, la procedencia y el tiempo ayudan a interpretar los hechos.
- El grafo debe actualizarse cuando cambia el entorno.
- Las consultas buscan entidades, relaciones y patrones.
- Las inferencias generan hechos derivados mediante reglas.
- No todas las relaciones son transitivas.
- El grafo de conocimiento aporta información al planificador de tareas.
- Los mapas semánticos combinan geometría, topología y significado.
- OpenCV y otros sistemas de percepción pueden alimentar el grafo.
- ROS 2 puede conectar percepción, conocimiento, planificación y ejecución.

---

### 4.5.48. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar entidades como vértices y relaciones como aristas |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce grafos dirigidos, etiquetados, ponderados y multigrafos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Ayuda a interpretar caminos semánticos, vecindades y componentes |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar atributos, etiquetas, diccionarios y listas de adyacencia |
| [3.1. BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Puede utilizarse para explorar entidades cercanas o relaciones por niveles |
| [3.2. DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | Permite recorrer cadenas semánticas y analizar subgrafos |
| [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades) | Permite identificar entidades importantes, grupos y relaciones estructurales |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#41-por-qué-los-grafos-son-importantes-en-robótica) | Sitúa los grafos semánticos dentro de las representaciones robóticas |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Un lugar obtenido mediante una consulta semántica puede convertirse en objetivo de navegación |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Las relaciones `puede_agarrar` o `alcanzable` pueden depender de la geometría y las colisiones |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#44-grafos-para-planificación-de-tareas) | El planificador utiliza el conocimiento para seleccionar acciones, objetos y lugares |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Los mapas semánticos pueden asociar conocimiento a poses y elementos del mapa |
| [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#71-librerías-y-herramientas-de-optimización-de-grafos) | Presenta herramientas para construir, consultar, visualizar y optimizar grafos |

---

### 4.5.49. Siguiente lectura recomendada

Después de estudiar cómo un robot representa objetos, lugares, personas y relaciones semánticas, las siguientes lecturas recomendadas son:

1. [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo pasar de relaciones descriptivas a restricciones matemáticas entre variables.

2. [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)  
   Para estudiar cómo ajustar variables del grafo cuando las observaciones contienen ruido o contradicciones.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam)  
   Para conectar el conocimiento semántico con mapas, poses, landmarks y observaciones.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam)  
   Para analizar cómo las poses y restricciones geométricas se representan y optimizan mediante grafos.

> **Idea de continuidad:**  
> Los apartados 4.1–4.5 han mostrado grafos que representan navegación, movimiento, tareas y conocimiento. El siguiente bloque estudia grafos cuyas aristas no solo describen relaciones, sino que introducen restricciones matemáticas que deben satisfacerse u optimizarse.

---

---

### Mini resumen del apartado 4

En robótica los vértices y aristas adquieren significado físico o lógico: lugares, configuraciones, tareas, objetos, observaciones y acciones. Los algoritmos de grafos se convierten así en herramientas de navegación, planificación y razonamiento.

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

## Bibliografía y enlaces de interés

- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Introducción a grafos de factores, variables, mediciones, modelos de ruido, priors y optimización no lineal.
- [Ceres Solver — Non-linear Least Squares](https://ceres-solver.org/nnls_tutorial.html) — Tutorial sobre formulación y resolución de problemas de mínimos cuadrados no lineales.
- [Ceres Solver — Covariance Estimation](https://ceres-solver.readthedocs.io/latest/nnls_covariance.html) — Explicación de covarianza, Jacobianos, incertidumbre y su relación con mínimos cuadrados.
- [g2o — General Graph Optimization, documentación matemática](https://github.com/RainerKuemmerle/g2o/blob/master/doc/g2o.tex) — Documentación sobre optimización de grafos, Gauss-Newton, Levenberg-Marquardt y problemas SLAM.


Hasta ahora, los grafos se han utilizado principalmente para representar:

- conexiones entre elementos;
- caminos posibles;
- dependencias entre tareas;
- configuraciones de un robot;
- objetos, lugares y relaciones semánticas.

En los apartados anteriores, una arista podía significar:

```text
dos lugares están conectados
una tarea depende de otra
dos configuraciones pueden enlazarse
un objeto está encima de una mesa
```

En los problemas de estimación y optimización aparece una interpretación nueva:

> Una arista puede expresar una ecuación o una restricción que relaciona las variables almacenadas en sus vértices.

Esta idea es fundamental en:

- Graph SLAM;
- Pose Graph SLAM;
- fusión sensorial;
- calibración;
- estimación de trayectorias;
- reconstrucción 3D;
- ajuste de mapas;
- optimización de poses;
- sistemas multi-robot.

Un robot recibe medidas ruidosas y, en general, incompatibles entre sí. La optimización busca los valores de las variables que hacen que el conjunto completo de restricciones sea lo más coherente posible.

```text
Variables desconocidas
        +
Mediciones entre variables
        +
Incertidumbre de cada medición
        ↓
Función de error global
        ↓
Optimización
        ↓
Estimación más coherente
```

La transición conceptual de este bloque es:

```text
Grafo como estructura de conexiones
        ↓
Grafo como sistema de restricciones
        ↓
Grafo como función matemática
        ↓
Grafo optimizado
```

---

## 🧠 Mapa del apartado

```mermaid
flowchart LR
    S5["5. Matemáticas para optimización en grafos"]
    S5 --> A["5.1. Grafos de restricciones"]
    S5 --> B["5.2. Variables, mediciones y errores"]
    S5 --> C["5.3. Coste y mínimos cuadrados"]
    S5 --> D["5.4. Incertidumbre e información"]
    S5 --> E["5.5. Priors y gauge"]
    S5 --> F["5.6. Optimización no lineal"]
    S5 --> G["5.7. Jacobianos y dispersidad"]
```

---

<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

En un grafo convencional, una arista indica que dos vértices están relacionados.

En un grafo de restricciones, una arista contiene además información matemática sobre **cómo deberían relacionarse** las variables asociadas a esos vértices.

Por ejemplo, dos poses de un robot pueden estar conectadas mediante una medición odométrica:

```text
x₀ ──z₀₁──> x₁
```

donde:

- \(x_0\) es la primera pose;
- \(x_1\) es la segunda pose;
- \(z_{01}\) es la transformación relativa medida entre ambas.

La arista no se limita a afirmar que las poses están conectadas. Expresa algo parecido a:

```text
Según el sensor, x₁ debería encontrarse a cierta distancia
y orientación respecto a x₀.
```

Si la relación actual entre \(x_0\) y \(x_1\) no coincide con la medición, aparece un error o **residuo**.

```mermaid
flowchart LR
    A["Grafo normal"]
    B["Vértices conectados"]
    C["Grafo de restricciones"]
    D["Variables desconocidas"]
    E["Mediciones"]
    F["Error o residuo"]
    G["Optimización"]
    H["Graph SLAM"]

    A --> B
    B --> C
    C --> D
    C --> E
    D --> F
    E --> F
    F --> G
    G --> H

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam"
```

### 5.1.1. Idea central

La idea principal puede resumirse así:

```text
En un grafo normal:
arista = existe una relación

En un grafo de restricciones:
arista = existe una relación matemática que debería cumplirse
```

Supongamos dos poses unidimensionales:

```text
x₀ = 2 m
x₁ = 6.4 m
```

La relación actual es:

```text
x₁ - x₀ = 4.4 m
```

Sin embargo, la odometría afirma que el robot se desplazó:

```text
z₀₁ = 4.0 m
```

La restricción no se cumple exactamente.

El error es:

$$
e_{01}=(x_1-x_0)-z_{01}
$$

Por tanto:

$$
e_{01}=4.4-4.0=0.4\text{ m}
$$

La optimización deberá modificar las variables para reducir ese error, teniendo en cuenta el resto de las restricciones del grafo.

### 5.1.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir un grafo normal de un grafo de restricciones;
2. interpretar los vértices como variables desconocidas;
3. interpretar una arista como una medición o factor;
4. diferenciar medición y predicción;
5. calcular un residuo sencillo;
6. comprender por qué las mediciones no suelen cumplirse exactamente;
7. representar incertidumbre mediante covarianza o información;
8. interpretar un error ponderado;
9. comprender por qué es necesario fijar una referencia;
10. distinguir restricciones de odometría, observación y prior;
11. reconocer la relación con Pose Graph SLAM;
12. entender cómo los errores locales forman un coste global.

### 5.1.3. Qué cambia respecto a un grafo convencional

En un grafo convencional puede bastar con almacenar:

```python
grafo.add_edge("A", "B")
```

La arista expresa conectividad.

En un grafo de restricciones, la arista necesita información adicional:

```text
medición
modelo
incertidumbre
función de error
```

Conceptualmente:

```python
grafo.add_edge(
    "x0",
    "x1",
    medicion=...,
    informacion=...,
)
```

La arista permite evaluar si los valores actuales de `x0` y `x1` son coherentes con la medición.

### 5.1.4. Variables en los vértices

Cada vértice representa una variable que se desea estimar.

En Pose Graph SLAM, una variable suele ser una pose:

$$
x_i =
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix}
$$

donde:

- \(x_i\) es la coordenada horizontal;
- \(y_i\) es la coordenada vertical;
- \(\theta_i\) es la orientación.

En otros problemas, los vértices pueden representar:

- puntos 3D;
- landmarks;
- parámetros de calibración;
- velocidades;
- sesgos de sensores;
- estados dinámicos;
- transformaciones entre sensores;
- posiciones de varios robots.

El grafo no obliga a que todos los vértices tengan el mismo tipo de variable.

### 5.1.5. Mediciones en las aristas

Una arista representa información que relaciona dos o más variables.

Para dos poses:

```text
xᵢ ──zᵢⱼ──> xⱼ
```

la medición \(z_{ij}\) describe cómo el sensor cree que se encuentra \(x_j\) respecto a \(x_i\).

En dos dimensiones puede incluir:

$$
z_{ij} =
\begin{bmatrix}
\Delta x_{ij}\\
\Delta y_{ij}\\
\Delta \theta_{ij}
\end{bmatrix}
$$

Esta medición puede proceder de:

- odometría de ruedas;
- lidar;
- cámara;
- IMU;
- GPS;
- escáner láser;
- reconocimiento de lugares;
- alineamiento de nubes de puntos;
- otro robot.

### 5.1.6. Conexión frente a restricción

Consideremos la arista:

```text
x₀ ───── x₁
```

Como conexión, solo indica:

> Las poses están relacionadas.

Como restricción, indica:

> La transformación de \(x_0\) a \(x_1\) debería ser aproximadamente igual a la medición \(z_{01}\).

Esta segunda interpretación permite formular una pregunta matemática:

```text
¿En qué medida incumplen las poses actuales la medición?
```

La respuesta será el error de la arista.

### 5.1.7. Estado actual y medición

Deben distinguirse dos fuentes de información.

#### Estado actual

Son los valores que el optimizador asigna actualmente a las variables:

```text
x₀ actual
x₁ actual
```

#### Medición

Es la relación observada por un sensor:

```text
z₀₁ medida
```

A partir del estado actual se calcula una relación predicha:

```text
h(x₀, x₁)
```

Después se compara con la medición:

```text
medición: z₀₁
predicción: h(x₀, x₁)
```

La diferencia produce el residuo.

### 5.1.8. Función de predicción

La función \(h\) expresa qué medición debería observarse si las variables actuales fueran correctas.

$$
\hat z_{ij}=h(x_i,x_j)
$$

El símbolo \(\hat z_{ij}\) representa la medición predicha.

En el caso unidimensional:

$$
h(x_i,x_j)=x_j-x_i
$$

Por ejemplo:

$$
x_i=2,\qquad x_j=6.4
$$

entonces:

$$
\hat z_{ij}=6.4-2=4.4
$$

Si el sensor midió \(4.0\), existe una discrepancia de \(0.4\).

### 5.1.9. Medición observada y medición predicha

La comparación central es:

| Elemento | Significado |
|---|---|
| \(z_{ij}\) | Medición proporcionada por el sensor |
| \(\hat z_{ij}\) | Medición predicha a partir del estado actual |
| \(e_{ij}\) | Diferencia entre ambas |

En forma conceptual:

$$
e_{ij}=\hat z_{ij}-z_{ij}
$$

o:

$$
e_{ij}=h(x_i,x_j)-z_{ij}
$$

En poses 2D no siempre puede utilizarse una resta directa, porque las orientaciones y transformaciones requieren operaciones geométricas adecuadas.

### 5.1.10. Error o residuo

El residuo indica cuánto incumple una arista su restricción.

```text
residuo pequeño
→ las variables son compatibles con la medición

residuo grande
→ las variables y la medición son poco compatibles
```

Para una medida escalar:

$$
e_{ij}=h(x_i,x_j)-z_{ij}
$$

Para una pose 2D, el residuo puede contener tres componentes:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

Esto permite distinguir:

- error horizontal;
- error vertical;
- error angular.

### 5.1.11. Ejemplo unidimensional completo

Supongamos:

$$
x_0=1.0\text{ m}
$$

$$
x_1=4.7\text{ m}
$$

La medición relativa es:

$$
z_{01}=3.5\text{ m}
$$

La predicción es:

$$
\hat z_{01}=x_1-x_0=4.7-1.0=3.7\text{ m}
$$

El residuo es:

$$
e_{01}=3.7-3.5=0.2\text{ m}
$$

El error cuadrático es:

$$
e_{01}^2=0.04\text{ m}^2
$$

Si solo existiera esta restricción, muchas parejas de valores podrían satisfacerla:

```text
x₀ = 0.0, x₁ = 3.5
x₀ = 1.0, x₁ = 4.5
x₀ = 8.0, x₁ = 11.5
```

Por ello es necesario fijar una referencia.

### 5.1.12. Dos poses en el plano

En dos dimensiones, cada pose puede representarse como:

$$
x_i=(p_i,\theta_i)
$$

con:

$$
p_i=
\begin{bmatrix}
x_i\\
y_i
\end{bmatrix}
$$

Supongamos:

```text
Pose 0:
x₀ = (1.0, 1.0, 0°)

Pose 1 actual:
x₁ = (4.2, 2.0, 18°)

Medición:
z₀₁ = (3.0, 0.5, 10°)
```

La transformación actual entre las poses no coincide exactamente con la medición.

La figura futura deberá mostrar simultáneamente:

- la pose inicial;
- la pose final actual;
- la relación relativa medida;
- la relación relativa predicha;
- el vector de error.

### 5.1.13. Sistemas de referencia

Una medición relativa suele expresarse en el sistema de referencia de la pose de origen.

Por ejemplo:

```text
z₀₁ = avanzar 3 m
       desplazarse 0.5 m a la izquierda
       girar 10°
```

Esto no equivale necesariamente a sumar directamente esos valores en el sistema global.

La orientación de \(x_0\) determina cómo deben rotarse los desplazamientos relativos antes de expresarlos en coordenadas globales.

### 5.1.14. Composición de transformaciones

La operación conceptual:

$$
x_j=x_i\oplus z_{ij}
$$

significa:

> Componer la pose \(x_i\) con la transformación relativa \(z_{ij}\).

El operador \(\oplus\) incluye:

- rotación del desplazamiento;
- suma de traslaciones;
- suma normalizada de orientaciones.

Para poses 2D:

$$
x_i=
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix},
\qquad
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta \theta
\end{bmatrix}
$$

la composición puede escribirse como:

$$
x_i\oplus z_{ij}=
\begin{bmatrix}
x_i+\cos\theta_i\Delta x-\sin\theta_i\Delta y\\
y_i+\sin\theta_i\Delta x+\cos\theta_i\Delta y\\
\theta_i+\Delta\theta
\end{bmatrix}
$$

La orientación final debe normalizarse.

### 5.1.15. Inversa de una pose

La pose inversa permite cambiar el sentido de una transformación.

Conceptualmente:

$$
x_i^{-1}
$$

representa la transformación que lleva desde el sistema global hasta el sistema asociado a \(x_i\).

La relación predicha entre dos poses puede obtenerse mediante:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Esta operación responde:

> Según las poses actuales, ¿dónde se encuentra \(x_j\) visto desde \(x_i\)?

### 5.1.16. Restricción relativa en SE(2)

Las poses planas pertenecen al grupo de transformaciones rígidas \(SE(2)\).

Sin entrar todavía en toda su teoría, una pose combina:

- una traslación 2D;
- una rotación.

La predicción relativa es:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

y el error compara la predicción con la medición:

$$
e_{ij}=z_{ij}^{-1}\oplus\hat z_{ij}
$$

El resultado vuelve a expresarse como un vector de error:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

### 5.1.17. Normalización del error angular

Los ángulos son periódicos:

```text
180° y -180° representan la misma orientación
359° y -1° están muy cerca
```

Una resta directa puede producir un error incorrecto.

Ejemplo:

```text
ángulo predicho = 179°
ángulo medido = -179°
resta directa = 358°
error real = -2°
```

Por ello el error angular debe normalizarse, por ejemplo, al intervalo:

$$
[-\pi,\pi)
$$

### 5.1.18. Por qué las restricciones no se cumplen exactamente

Las mediciones contienen ruido debido a:

- deslizamiento de ruedas;
- resolución limitada;
- vibraciones;
- iluminación;
- errores de calibración;
- asociación incorrecta de datos;
- aproximaciones del modelo;
- integración acumulada;
- objetos dinámicos;
- latencia;
- cuantización.

Si todas las restricciones fueran exactas y compatibles, no sería necesaria una optimización estadística.

En un sistema real es normal que varias aristas propongan relaciones ligeramente diferentes.

### 5.1.19. De error vectorial a coste escalar

Un optimizador necesita comparar soluciones mediante un valor escalar.

Una opción sencilla es utilizar el error cuadrático:

$$
\|e_{ij}\|^2=e_{ij}^{T}e_{ij}
$$

Para:

$$
e_{ij}=
\begin{bmatrix}
0.2\\
-0.1\\
0.05
\end{bmatrix}
$$

se obtiene:

$$
\|e_{ij}\|^2=0.2^2+(-0.1)^2+0.05^2
$$

Sin embargo, no todas las componentes tienen la misma unidad ni la misma fiabilidad. Por eso se introduce una ponderación.

### 5.1.20. Incertidumbre de una medición

Una medición no debería interpretarse sin conocer su incertidumbre.

Por ejemplo:

```text
Sensor A:
desplazamiento = 2.0 m
incertidumbre = pequeña

Sensor B:
desplazamiento = 2.2 m
incertidumbre = grande
```

Aunque las medidas difieran, la primera debería influir más en la solución.

La incertidumbre puede representarse mediante una matriz de covarianza:

$$
\Sigma_{ij}
$$

En una pose 2D, esta matriz puede describir incertidumbre en:

- \(\Delta x\);
- \(\Delta y\);
- \(\Delta\theta\);
- correlaciones entre componentes.

### 5.1.21. Matriz de covarianza

Una matriz diagonal sencilla puede ser:

$$
\Sigma_{ij}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

Valores pequeños indican gran precisión.

Valores grandes indican mayor incertidumbre.

Las componentes fuera de la diagonal permiten expresar correlaciones, por ejemplo, que el error longitudinal y el angular no sean independientes.

### 5.1.22. Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{ij}=\Sigma_{ij}^{-1}
$$

La interpretación se invierte:

```text
covarianza pequeña
→ información grande
→ restricción fuerte

covarianza grande
→ información pequeña
→ restricción débil
```

En bibliotecas de optimización es frecuente almacenar la matriz de información directamente en la arista.

### 5.1.23. Error ponderado

El coste de una restricción puede escribirse como:

$$
E_{ij}=e_{ij}^{T}\Omega_{ij}e_{ij}
$$

Esta expresión tiene tres elementos:

1. \(e_{ij}\): incumplimiento de la restricción;
2. \(\Omega_{ij}\): confianza asignada a cada dirección;
3. \(E_{ij}\): coste escalar de la arista.

Una misma discrepancia produce un coste mayor si la medición se considera muy precisa.

### 5.1.24. Ejemplo de ponderación

Supongamos un error escalar:

$$
e=0.2
$$

#### Medición precisa

$$
\sigma^2=0.01,
\qquad
\Omega=100
$$

$$
E=e^2\Omega=0.2^2\cdot100=4
$$

#### Medición poco precisa

$$
\sigma^2=1,
\qquad
\Omega=1
$$

$$
E=0.2^2\cdot1=0.04
$$

La discrepancia geométrica es la misma, pero el optimizador penaliza mucho más el incumplimiento de la medida precisa.

### 5.1.25. Restricción de odometría

Una restricción de odometría conecta poses consecutivas:

```text
x₀ → x₁ → x₂ → x₃
```

Cada arista almacena el movimiento estimado entre dos instantes.

Estas restricciones suelen ser:

- abundantes;
- locales;
- relativamente precisas a corto plazo;
- propensas a acumular deriva.

La odometría construye una trayectoria inicial, pero no suele ser suficiente para mantener consistencia global.

### 5.1.26. Restricción de cierre de ciclo

Un cierre de ciclo conecta poses alejadas temporalmente que corresponden a un mismo lugar:

```text
x₀ → x₁ → x₂ → x₃ → x₄
 ↑                    │
 └──── cierre ────────┘
```

La arista indica que el robot ha regresado a una zona conocida.

Si la odometría ha acumulado deriva, la pose actual puede no coincidir con la anterior. El cierre de ciclo introduce una restricción que obliga a repartir la corrección por la trayectoria.

### 5.1.27. Restricción de observación de landmark

En un modelo con landmarks pueden aparecer dos tipos de vértices:

```text
xᵢ = pose del robot
lⱼ = landmark
```

Una observación conecta ambos:

```text
xᵢ ──zᵢⱼ──> lⱼ
```

La restricción expresa la posición relativa del landmark vista desde la pose.

Varias observaciones del mismo landmark relacionan diferentes poses y ayudan a corregir la trayectoria.

### 5.1.28. Restricción prior

Un prior fija o favorece un valor absoluto:

```text
prior ──> x₀
```

Puede escribirse como:

$$
e_0=x_0-\bar x_0
$$

donde \(\bar x_0\) es la pose de referencia.

En Pose Graph SLAM suele fijarse la primera pose:

```text
x₀ = (0, 0, 0)
```

Esto elimina la libertad de trasladar o rotar todo el grafo sin cambiar las relaciones internas.

### 5.1.29. Libertad gauge

Si el grafo solo contiene relaciones relativas, todas las poses pueden trasladarse conjuntamente sin modificar los residuos.

Por ejemplo:

```text
Solución A:
x₀ = 0
x₁ = 2
x₂ = 5

Solución B:
x₀ = 100
x₁ = 102
x₂ = 105
```

Las diferencias relativas son idénticas.

En 2D también puede rotarse todo el conjunto.

Esta ambigüedad se denomina libertad de gauge. Para obtener una solución única debe fijarse una referencia o añadir un prior.

### 5.1.30. Consistencia local y global

Una arista evalúa consistencia local entre las variables que conecta.

El conjunto de todas las aristas determina la consistencia global.

Puede ocurrir que:

- cada medición consecutiva parezca razonable;
- la trayectoria completa no cierre correctamente;
- un cierre de ciclo revele el error acumulado.

La optimización no corrige una única arista aislada. Ajusta muchas variables para reducir el coste total.

### 5.1.31. Del residuo local al coste global

Si el grafo contiene varias restricciones, el coste total es:

$$
F(x)=\sum_{(i,j)\in E}
e_{ij}(x_i,x_j)^T
\Omega_{ij}
e_{ij}(x_i,x_j)
$$

donde:

- \(x\) representa todas las variables;
- \(E\) es el conjunto de aristas;
- cada arista aporta un término;
- la optimización busca minimizar \(F(x)\).

Conceptualmente:

```text
coste global
=
error de odometría 0→1
+
error de odometría 1→2
+
error de observación
+
error de cierre de ciclo
+
error del prior
```

### 5.1.32. Compromiso entre restricciones

Dos restricciones pueden proponer valores incompatibles.

Ejemplo:

```text
Odometría:
x₂ debería estar en 4.2 m

Cierre de ciclo:
x₂ debería estar en 4.0 m
```

La solución depende de:

- la incertidumbre de la odometría;
- la incertidumbre del cierre;
- las demás restricciones;
- la estructura completa del grafo.

El optimizador busca un compromiso ponderado, no decide simplemente que una medida es correcta y la otra incorrecta.

### 5.1.33. Redistribución del error

Supongamos una cadena de poses cuya odometría acumula un error de un metro.

Sin cierre de ciclo:

```text
el error permanece acumulado al final
```

Con cierre de ciclo:

```text
el error se reparte entre varias poses
```

La trayectoria puede deformarse ligeramente en muchos puntos para cumplir mejor el conjunto completo de restricciones.

Esta redistribución es una de las ideas visuales más importantes de Graph SLAM.

### 5.1.34. Grafo de variables y factores

En algunos textos se utiliza un **factor graph**.

En él se distinguen:

- nodos de variable;
- nodos de factor.

```text
x₀ ── f₀₁ ── x₁
```

El factor \(f_{01}\) representa la restricción o función de coste.

Un pose graph suele dibujar la medición directamente como una arista. Ambas representaciones expresan la misma idea fundamental:

> El coste global se descompone en términos locales que dependen de grupos pequeños de variables.

### 5.1.35. Aridad de una restricción

Una restricción puede depender de distinto número de variables.

#### Unaria

Depende de una variable:

```text
prior sobre x₀
```

#### Binaria

Depende de dos variables:

```text
odometría entre xᵢ y xⱼ
```

#### De mayor aridad

Puede depender de tres o más variables:

```text
restricción de calibración
modelo dinámico complejo
factor inercial
```

En un grafo de factores, esta aridad se representa de forma explícita mediante las conexiones del factor.

### 5.1.36. De medición a función

Una medida por sí sola no basta. También se necesita un modelo que explique cómo se relaciona con las variables.

La arista contiene conceptualmente:

```text
zᵢⱼ       medición
h(xᵢ,xⱼ)  predicción
eᵢⱼ       residuo
Ωᵢⱼ       información
```

El término de coste es:

$$
E_{ij}(x_i,x_j)=e_{ij}^T\Omega_{ij}e_{ij}
$$

Por ello una arista de optimización puede interpretarse como una pequeña función matemática conectada a sus variables.

### 5.1.37. Solución inicial

Los métodos iterativos necesitan una estimación inicial.

En Pose Graph SLAM suele obtenerse integrando la odometría:

```text
x₀ conocido
x₁ = x₀ ⊕ z₀₁
x₂ = x₁ ⊕ z₁₂
x₃ = x₂ ⊕ z₂₃
```

Esta trayectoria inicial puede contener deriva, pero proporciona un punto desde el que comenzar la optimización.

Una mala inicialización puede:

- ralentizar la convergencia;
- conducir a una solución local incorrecta;
- hacer que el problema diverja;
- dificultar la asociación de datos.

### 5.1.38. Linealización

Las restricciones de poses suelen ser no lineales debido a las rotaciones.

Para optimizarlas se aproximan localmente mediante una expansión de primer orden:

$$
e(x+\Delta x)\approx e(x)+J\Delta x
$$

donde \(J\) es el jacobiano.

La linealización permite convertir temporalmente el problema en un sistema lineal que calcula una corrección \(\Delta x\).

Después:

```text
se actualizan las poses
se vuelven a calcular los errores
se repite el proceso
```

Este apartado solo introduce la idea. Los siguientes apartados desarrollarán la optimización con más detalle.

### 5.1.39. Jacobianos como sensibilidad

Un jacobiano indica cómo cambia el error cuando cambia una variable.

Para una restricción entre \(x_i\) y \(x_j\):

$$
J_i=\frac{\partial e_{ij}}{\partial x_i}
$$

$$
J_j=\frac{\partial e_{ij}}{\partial x_j}
$$

Interpretación:

```text
Si modifico ligeramente xᵢ,
¿cuánto cambia el error?

Si modifico ligeramente xⱼ,
¿cuánto cambia el error?
```

La estructura dispersa de estos jacobianos está relacionada directamente con la estructura del grafo.

### 5.1.40. Estructura dispersa

Cada restricción solo depende de unas pocas variables.

Por ejemplo, una arista binaria conecta únicamente:

```text
xᵢ y xⱼ
```

Por tanto, su jacobiano solo afecta a los bloques correspondientes a esas variables.

En un grafo grande, la matriz global contiene muchos ceros.

Esta dispersidad permite resolver problemas con miles o millones de variables de forma mucho más eficiente que si todas estuvieran relacionadas con todas.

### 5.1.41. Restricciones incorrectas

No todas las mediciones son válidas.

Un falso cierre de ciclo puede afirmar que dos lugares diferentes son el mismo.

Esto introduce una restricción incorrecta que puede deformar gravemente todo el mapa.

Las causas incluyen:

- percepción ambigua;
- objetos repetidos;
- asociaciones incorrectas;
- fallos del sensor;
- entornos simétricos;
- datos dinámicos.

Más adelante pueden utilizarse:

- funciones de pérdida robustas;
- comprobaciones geométricas;
- selección de inliers;
- conmutadores;
- rechazo de outliers.

### 5.1.42. Errores comunes

#### Tratar la arista solo como una línea

En optimización, la arista contiene una función, una medición y una incertidumbre.

#### Confundir pose global y medición relativa

La medición \(z_{ij}\) se expresa normalmente respecto a una pose, no directamente en el sistema global.

#### Restar poses sin considerar rotaciones

Las poses deben componerse e invertirse correctamente.

#### Ignorar la normalización angular

Una diferencia cercana a \(2\pi\) puede representar un error angular muy pequeño.

#### Usar todas las medidas con el mismo peso

Las incertidumbres pueden ser muy diferentes.

#### No fijar una referencia

El problema tendrá libertad gauge y la solución no será única.

#### Creer que optimizar significa cumplir todas las aristas exactamente

Con ruido e incompatibilidades, el objetivo es reducir el error total ponderado.

#### Confundir residuo con error físico absoluto

El residuo mide incompatibilidad con el modelo y la medición, no necesariamente la distancia real al valor verdadero.

#### No revisar restricciones incorrectas

Una arista errónea puede afectar a muchas variables.

### 5.1.43. Criterios para construir un buen grafo de restricciones

Un modelo correcto debería definir:

1. **variables claras:** se conoce qué representa cada vértice;
2. **mediciones explícitas:** cada arista almacena una observación concreta;
3. **dirección coherente:** se sabe si la medida expresa \(i\rightarrow j\) o \(j\rightarrow i\);
4. **sistemas de referencia documentados:** cada transformación tiene un frame;
5. **función de predicción:** se conoce cómo obtener \(\hat z\);
6. **residuo adecuado:** respeta la geometría de las variables;
7. **ángulos normalizados:** se evita la discontinuidad;
8. **incertidumbre válida:** cada medición tiene covarianza o información;
9. **prior o referencia:** se elimina la libertad gauge;
10. **inicialización razonable:** las variables comienzan cerca de una solución útil;
11. **validación de mediciones:** se detectan restricciones incompatibles;
12. **unidades coherentes:** traslación y rotación se ponderan correctamente;
13. **trazabilidad:** puede identificarse el sensor que produjo cada arista;
14. **comprobaciones numéricas:** las matrices son finitas y consistentes.

### 5.1.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un pose graph?
2. ¿Qué información añade una arista de restricción respecto a una arista normal?
3. ¿Qué diferencia existe entre \(z_{ij}\) y \(\hat z_{ij}\)?
4. ¿Qué representa el residuo \(e_{ij}\)?
5. ¿Cómo se calcula una predicción relativa en una dimensión?
6. ¿Por qué no siempre puede utilizarse una resta directa entre poses 2D?
7. ¿Qué función tiene el operador \(\oplus\)?
8. ¿Por qué debe normalizarse el error angular?
9. ¿Qué representa una matriz de covarianza?
10. ¿Qué representa una matriz de información?
11. ¿Cómo influye una restricción muy precisa en el coste?
12. ¿Qué diferencia existe entre una restricción de odometría y un cierre de ciclo?
13. ¿Qué es un prior?
14. ¿Qué significa libertad gauge?
15. ¿Por qué el error de una trayectoria puede redistribuirse?
16. ¿Cómo se obtiene el coste global?
17. ¿Qué es un factor?
18. ¿Por qué la matriz global suele ser dispersa?
19. ¿Para qué sirve una estimación inicial?
20. ¿Qué riesgo introduce un cierre de ciclo incorrecto?

---

### 5.1.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `01_grafo_restricciones_basico.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/01_grafo_restricciones_basico.py)

El ejemplo transforma una arista convencional en una **restricción matemática entre dos poses**. Los vértices contienen las estimaciones de las poses y la arista contiene:

- la medición relativa;
- las desviaciones estándar;
- la matriz de covarianza;
- la matriz de información;
- el sensor que produjo la medida;
- el sistema de referencia en el que está expresada.

El grafo utilizado es:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

Los valores deterministas del ejemplo son:

```python
MEDICION_Z01 = np.array([3.0, 0.5, radians(10.0)], dtype=float)
SIGMAS_Z01 = np.array([0.20, 0.30, radians(5.0)], dtype=float)


```

Por tanto:

```text
x0            = (1.0 m, 1.0 m, 0°)
x1 inicial    = (4.2 m, 2.0 m, 18°)
z01           = (3.0 m, 0.5 m, 10°)
sigmas z01    = (0.20 m, 0.30 m, 5°)
x1 esperada   = (4.0 m, 1.5 m, 10°)
```

#### Normalización angular

Los ángulos se normalizan al intervalo:

$$
[-\pi,\pi)
$$

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    return (float(angulo) + pi) % (2.0 * pi) - pi
```

Esto evita interpretar como grande una diferencia angular que atraviesa el límite entre $-\pi$ y $\pi$.

Por ejemplo, $358^\circ$ se normaliza como $-2^\circ$.

#### Conversión entre poses y matrices homogéneas

Una pose plana se representa como:

$$
x=
\begin{bmatrix}
x & y & \theta
\end{bmatrix}^T
$$

La función siguiente la convierte en una matriz homogénea de $SE(2)$:

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    x, y, theta = np.asarray(pose, dtype=float)
    c = cos(theta)
    s = sin(theta)

    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

La operación inversa recupera la pose desde la matriz:

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea SE(2) en una pose (x, y, theta)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener dimensiones 3x3.")

    theta = atan2(matriz[1, 0], matriz[0, 0])

    return np.array(
        [
            matriz[0, 2],
            matriz[1, 2],
            normalizar_angulo(theta),
        ],
        dtype=float,
    )
```

Estas dos funciones permiten realizar las composiciones e inversiones mediante multiplicación matricial.

#### Composición de poses

La composición:

$$
x_j=x_i\oplus z_{ij}
$$

se implementa con:

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante composición de transformaciones."""

    matriz_compuesta = pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    return matriz_a_pose_se2(matriz_compuesta)
```

En este ejemplo se utiliza para calcular dónde debería encontrarse `x1` después de aplicar la medición `z01` sobre `x0`.

#### Inversa de una pose

La transformación inversa permite cambiar el sentido o el sistema de referencia de una pose:

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose SE(2)."""

    matriz_inversa = np.linalg.inv(pose_a_matriz_se2(pose))
    return matriz_a_pose_se2(matriz_inversa)
```

#### Relación relativa predicha

La relación que predicen los valores actuales de las poses es:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

```python
def calcular_pose_relativa(pose_i, pose_j):
    """Calcula la pose de j expresada en el sistema local de i."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

Para el estado inicial del ejemplo se obtiene aproximadamente:

```text
ẑ01 = (3.2 m, 1.0 m, 18°)
```

Esta predicción no coincide con la medición de odometría.

#### Pose esperada a partir de la medición

```python
def calcular_pose_esperada(pose_i, medicion_relativa):
    """Propaga una medición relativa desde la pose de origen."""

    return componer_poses_se2(pose_i, medicion_relativa)
```

La operación realizada es:

$$
x_1^*=x_0\oplus z_{01}
$$

y produce:

```text
x1* = (4.0 m, 1.5 m, 10°)
```

#### Residuo en SE(2)

El residuo compara la medición con la relación predicha:

$$
e_{01}=z_{01}^{-1}\oplus\hat z_{01}
$$

```python
def calcular_residuo_se2(medicion, prediccion):
    """Calcula z^-1 ⊕ z_hat y devuelve un vector (ex, ey, e_theta)."""

    residuo = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

El residuo inicial calculado es aproximadamente:

```text
ex     = 0.283786 m
ey     = 0.457674 m
etheta = 0.139626 rad = 8°
```

Los componentes traslacionales no coinciden exactamente con la diferencia global entre las posiciones porque el residuo se expresa en el sistema de referencia de la medición.

#### Error visual global

Para acompañar la explicación geométrica se calcula también una diferencia intuitiva entre la pose esperada y la pose actual:

```python
def calcular_error_visual_global(pose_esperada, pose_actual):
    """Error intuitivo dibujado entre la pose esperada y la actual."""

    return np.array(
        [
            pose_actual[0] - pose_esperada[0],
            pose_actual[1] - pose_esperada[1],
            normalizar_angulo(pose_actual[2] - pose_esperada[2]),
        ],
        dtype=float,
    )
```

En coordenadas globales:

```text
Δx = 0.20 m
Δy = 0.50 m
Δθ = 8°
```

Este vector es útil para dibujar la flecha roja de error, aunque el coste matemático se calcula con el residuo de $SE(2)$.

#### Matriz de covarianza

Las desviaciones estándar de la medición se convierten en una covarianza diagonal:

$$
\Sigma_{01}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

```python
def crear_covarianza(sigmas):
    """Crea una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return np.diag(sigmas**2)
```

La función comprueba que:

- existan exactamente tres desviaciones estándar;
- todas sean positivas.

#### Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{01}=\Sigma_{01}^{-1}
$$

```python
def calcular_matriz_informacion(covarianza):
    """Calcula Ω = Σ^-1 comprobando que la matriz sea invertible."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener dimensiones 3x3.")

    if not np.allclose(covarianza, covarianza.T):
        raise ValueError("La covarianza debe ser simétrica.")

    autovalores = np.linalg.eigvalsh(covarianza)

    if np.any(autovalores <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

Antes de invertirla se comprueba que la covarianza:

- tenga dimensiones $3\times3$;
- sea simétrica;
- sea definida positiva.

Una varianza pequeña produce un valor de información grande y, por tanto, una penalización mayor para el error correspondiente.

#### Error cuadrático sin ponderar

```python
def calcular_error_cuadratico(residuo):
    """Calcula ||e||² sin ponderación."""

    residuo = np.asarray(residuo, dtype=float)
    return float(residuo.T @ residuo)
```

La expresión utilizada es:

$$
\lVert e_{01}\rVert^2=e_{01}^Te_{01}
$$

Este valor no considera que las distintas componentes tengan precisiones diferentes.

#### Coste ponderado de la restricción

```python
def calcular_error_ponderado(residuo, informacion):
    """Calcula el coste de Mahalanobis eᵀΩe."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    return float(residuo.T @ informacion @ residuo)
```

El coste de Mahalanobis es:

$$
E_{01}=e_{01}^T\Omega_{01}e_{01}
$$

En el estado inicial:

```text
E01 = 6.900754
```

Después de corregir `x1` para hacerla coincidir con la pose esperada:

```text
E01 ≈ 0
```

#### Interpolación de la corrección

La corrección visual mueve progresivamente `x1` desde su estimación inicial hasta la pose que satisface la restricción:

```python
def interpolar_pose(pose_inicial, pose_final, alpha):
    """Interpola traslación y el camino angular más corto entre dos poses."""

    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer al intervalo [0, 1].")

    pose_inicial = np.asarray(pose_inicial, dtype=float)
    pose_final = np.asarray(pose_final, dtype=float)

    diferencia_angular = normalizar_angulo(
        pose_final[2] - pose_inicial[2]
    )

    return np.array(
        [
            (1.0 - alpha) * pose_inicial[0] + alpha * pose_final[0],
            (1.0 - alpha) * pose_inicial[1] + alpha * pose_final[1],
            normalizar_angulo(
                pose_inicial[2] + alpha * diferencia_angular
            ),
        ],
        dtype=float,
    )
```

La traslación se interpola linealmente. La orientación sigue el camino angular normalizado más corto.

La parte del script que genera los pasos de corrección es:

```python
for index in range(1, correction_steps + 1):
    alpha = index / correction_steps
    current_pose = interpolar_pose(
        POSE_X1_INICIAL,
        expected_pose,
        alpha,
    )
    evaluation = evaluar_restriccion(graph, current_pose)

    add(
        evaluation,
        "correction",
        (
            f"Corrección de x1: paso {index}/{correction_steps}. "
            "La predicción se acerca a la medición y el coste disminuye."
        ),
        correction_alpha=alpha,
        focus="correction",
        show_constraint_details=True,
        show_geometry=True,
        show_pose_x0=True,
        show_pose_x1=True,
        show_expected_pose=True,
        show_measurement=True,
        show_prediction=True,
        show_translation_error=True,
        show_angular_error=True,
        show_uncertainty=True,
        show_prior=True,
        show_cost=True,
    )
```

En cada paso se vuelven a calcular:

```text
predicción
residuo
error visual
error cuadrático
coste ponderado
```

Por ello, los valores mostrados durante la animación no están precalculados manualmente: proceden de evaluar nuevamente la restricción.

#### Creación del grafo de restricciones

```python
def crear_grafo_restricciones():
    """Crea dos poses, un prior y una restricción relativa de odometría."""

    covarianza = crear_covarianza(SIGMAS_Z01)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.DiGraph()
    graph.graph["name"] = "Restricción básica entre dos poses"
    graph.graph["prior"] = {
        "node": "x0",
        "mean": POSE_X0.copy(),
        "fixed": True,
        "description": "La primera pose fija el sistema de referencia.",
    }

    graph.add_node(
        "x0",
        pose=POSE_X0.copy(),
        fixed=True,
        label="x0",
        description="Pose inicial fijada por un prior.",
    )
    graph.add_node(
        "x1",
        pose=POSE_X1_INICIAL.copy(),
        fixed=False,
        label="x1",
        description="Pose actual con error respecto a la medición.",
    )

    graph.add_edge(
        "x0",
        "x1",
        relation="restriccion_relativa",
        sensor="odometria",
        measurement=MEDICION_Z01.copy(),
        sigmas=SIGMAS_Z01.copy(),
        covariance=covarianza,
        information=informacion,
        frame="x0",
    )

    return graph
```

El grafo contiene exactamente dos vértices:

```text
x0: pose fijada por el prior
x1: pose variable que debe corregirse
```

La arista dirigida `x0 → x1` almacena:

```text
relation    = restriccion_relativa
sensor      = odometria
measurement = z01
sigmas      = desviaciones estándar
covariance  = Σ01
information = Ω01
frame       = x0
```

La dirección indica que la medición describe la pose de `x1` respecto al sistema local de `x0`.

#### Evaluación completa de la restricción

```python
def evaluar_restriccion(graph, pose_x1):
    """Calcula predicción, residuo, error visual y costes de la arista."""

    pose_x0 = np.asarray(graph.nodes["x0"]["pose"], dtype=float)
    edge = graph.edges["x0", "x1"]
    medicion = np.asarray(edge["measurement"], dtype=float)
    informacion = np.asarray(edge["information"], dtype=float)

    prediccion = calcular_pose_relativa(pose_x0, pose_x1)
    pose_esperada = calcular_pose_esperada(pose_x0, medicion)
    residuo = calcular_residuo_se2(medicion, prediccion)
    error_visual = calcular_error_visual_global(pose_esperada, pose_x1)

    return {
        "pose_x0": pose_x0.copy(),
        "pose_x1": np.asarray(pose_x1, dtype=float).copy(),
        "pose_x1_esperada": pose_esperada,
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "residual": residuo,
        "visual_error": error_visual,
        "unweighted_error": calcular_error_cuadratico(residuo),
        "weighted_error": calcular_error_ponderado(residuo, informacion),
        "covariance": np.asarray(edge["covariance"], dtype=float).copy(),
        "information": informacion.copy(),
        "sigmas": np.asarray(edge["sigmas"], dtype=float).copy(),
    }
```

Esta función reúne todos los cálculos necesarios:

1. recupera `x0` y los atributos de la arista;
2. calcula la relación relativa predicha;
3. calcula la pose esperada;
4. obtiene el residuo en $SE(2)$;
5. obtiene el error visual global;
6. calcula el error sin ponderar;
7. calcula el coste ponderado;
8. devuelve la covarianza, la información y las desviaciones estándar.

De esta forma, una sola llamada produce toda la información utilizada para comparar el estado actual con la medición.

#### Validación de las operaciones en SE(2)

```python
def validar_transformaciones():
    """Comprueba identidad, inversión, composición y normalización angular."""

    identity_pose = np.zeros(3, dtype=float)
    test_pose = np.array([2.0, -1.0, radians(37.0)], dtype=float)

    if not np.allclose(
        componer_poses_se2(test_pose, identity_pose),
        test_pose,
        atol=1e-10,
    ):
        raise ValueError("La identidad por la derecha no se cumple.")

    if not np.allclose(
        componer_poses_se2(identity_pose, test_pose),
        test_pose,
        atol=1e-10,
    ):
        raise ValueError("La identidad por la izquierda no se cumple.")

    composed_inverse = componer_poses_se2(test_pose, invertir_pose_se2(test_pose))

    if not np.allclose(composed_inverse, identity_pose, atol=1e-10):
        raise ValueError("La inversión SE(2) no produce la identidad.")

    wrapped = normalizar_angulo(radians(358.0))

    if not np.isclose(degrees(wrapped), -2.0, atol=1e-10):
        raise ValueError("La normalización angular no trata correctamente 358°.")
```

Se comprueba que:

- la pose identidad no modifica otra pose;
- la identidad funciona por la izquierda y por la derecha;
- una pose compuesta con su inversa produce la identidad;
- $358^\circ$ se normaliza correctamente como $-2^\circ$.

#### Validación del grafo

```python
def validar_grafo_restricciones(graph):
    """Comprueba nodos, prior, medición e incertidumbre del ejemplo."""

    if not isinstance(graph, nx.DiGraph):
        raise TypeError("El grafo debe ser un nx.DiGraph.")

    if set(graph.nodes()) != {"x0", "x1"}:
        raise ValueError("El ejemplo debe contener exactamente x0 y x1.")

    if not graph.has_edge("x0", "x1"):
        raise ValueError("Debe existir la restricción dirigida x0→x1.")

    if not graph.nodes["x0"].get("fixed", False):
        raise ValueError("x0 debe estar fijada por un prior.")

    edge = graph.edges["x0", "x1"]

    for field in (
        "measurement",
        "covariance",
        "information",
        "sensor",
    ):
        if field not in edge:
            raise ValueError(f"Falta el atributo de arista {field!r}.")

    covariance = np.asarray(edge["covariance"], dtype=float)
    information = np.asarray(edge["information"], dtype=float)

    if not np.allclose(covariance @ information, np.eye(3), atol=1e-10):
        raise ValueError("ΣΩ debe ser la matriz identidad.")
```

La validación exige:

- un `nx.DiGraph`;
- exactamente los nodos `x0` y `x1`;
- la arista dirigida `x0 → x1`;
- un prior que fije `x0`;
- medición, covarianza, información y sensor en la arista;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba los valores esenciales antes y después de la corrección."""

    initial = result["initial"]
    final = result["final"]
    expected_pose = result["expected_pose"]

    if initial["weighted_error"] <= 0.0:
        raise ValueError("El coste inicial debe ser positivo.")

    if not np.allclose(
        expected_pose,
        np.array([4.0, 1.5, radians(10.0)]),
        atol=1e-10,
    ):
        raise ValueError("La pose esperada no coincide con x0 ⊕ z01.")

    if not np.allclose(final["residual"], np.zeros(3), atol=1e-10):
        raise ValueError("El residuo final debe ser aproximadamente cero.")

    if final["weighted_error"] > 1e-16:
        raise ValueError("El coste final debe ser aproximadamente cero.")

    if initial["weighted_error"] <= final["weighted_error"]:
        raise ValueError("La corrección debe reducir el coste.")

    if len(result["states"]) < 45:
        raise ValueError("La animación debe contener suficientes estados didácticos.")

    graph.nodes["x1"]["pose"] = expected_pose.copy()
    graph.edges["x0", "x1"]["initial_prediction"] = initial["prediction"].copy()
    graph.edges["x0", "x1"]["initial_residual"] = initial["residual"].copy()
    graph.edges["x0", "x1"]["initial_weighted_error"] = initial[
        "weighted_error"
    ]
    graph.edges["x0", "x1"]["final_prediction"] = final["prediction"].copy()
    graph.edges["x0", "x1"]["final_residual"] = final["residual"].copy()
    graph.edges["x0", "x1"]["final_weighted_error"] = final[
        "weighted_error"
    ]
```

La comprobación final verifica que:

- el coste inicial sea positivo;
- la pose esperada sea `(4.0, 1.5, 10°)`;
- el residuo final sea aproximadamente cero;
- el coste final sea aproximadamente cero;
- la corrección reduzca el coste;
- exista una secuencia suficientemente extensa de estados didácticos.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Vértices | 2 |
| Restricciones relativas | 1 |
| Prior | 1 |
| Estados de animación | 53 |
| Coste ponderado inicial | `6.900754` |
| Coste ponderado final | `≈ 0` |
| Error global inicial en $x$ | `0.20 m` |
| Error global inicial en $y$ | `0.50 m` |
| Error angular inicial | `8°` |
| Pose corregida | `(4.0 m, 1.5 m, 10°)` |

---

### 5.1.46. Resultado visual

![Grafo básico de restricciones entre dos poses](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/01_grafo_restricciones_basico.png)

La imagen resume la transición desde una conexión convencional hasta una restricción matemática entre poses.

En la vista geométrica se distinguen:

- `x0`, fijada por un prior;
- la posición inicial de `x1`;
- la posición esperada según la medición;
- la posición corregida;
- la transformación relativa medida;
- la transformación predicha;
- la incertidumbre de la medición;
- el error de traslación y orientación.

El panel del grafo muestra que la arista `x0 → x1` no representa únicamente conectividad. Contiene la medición $z_{01}$, la covarianza $\Sigma_{01}$, la información $\Omega_{01}$, el residuo y el coste.

La comparación numérica permite observar el objetivo de la corrección:

```text
Antes:
medición ≠ predicción
residuo distinto de cero
coste = 6.900754

Después:
medición ≈ predicción
residuo ≈ 0
coste ≈ 0
```

El pequeño pose graph incluido al final anticipa el siguiente paso: cuando existen muchas poses, odometrías y cierres de ciclo, la optimización debe reducir simultáneamente la suma de los costes de todas las aristas.

---

### 5.1.47. Vídeo o demostración visual

[01_grafo_restricciones_basico.webm](https://github.com/user-attachments/assets/2c1dc9c2-2a4f-4f02-84d3-492306ef0632)

El vídeo recoge la animación completa de principio a fin.

La demostración comienza con dos vértices unidos por una arista convencional. A continuación, la arista incorpora una medición de odometría, una covarianza y una matriz de información, convirtiéndose en una restricción matemática.

Durante la animación se muestran progresivamente:

1. la conexión inicial entre `x0` y `x1`;
2. la medición relativa `z01`;
3. las poses y sus sistemas de referencia locales;
4. la pose esperada `x1*`;
5. la relación predicha por las estimaciones actuales;
6. el error de traslación;
7. el error angular;
8. el residuo completo en $SE(2)$;
9. la incertidumbre de la medición;
10. la matriz de información;
11. el coste ponderado de la arista;
12. el prior que fija `x0`;
13. la corrección progresiva de `x1`;
14. la reducción del residuo y del coste;
15. la transición final hacia un pose graph con varias restricciones.

La parte central del vídeo muestra cómo `x1` se desplaza desde:

```text
(4.2 m, 2.0 m, 18°)
```

hasta:

```text
(4.0 m, 1.5 m, 10°)
```

A medida que la pose se corrige, la predicción se aproxima a la medición y el coste ponderado disminuye hasta un valor aproximadamente nulo.

La animación no implementa todavía un algoritmo completo como Gauss-Newton o Levenberg–Marquardt. La interpolación sirve para visualizar el objetivo que tendrá posteriormente el optimizador:

$$
\underset{x}{\operatorname{minimizar}}
\sum_{(i,j)\in E}
e_{ij}^T\Omega_{ij}e_{ij}
$$

El vídeo funciona, por tanto, como transición entre un grafo convencional y la formulación matemática utilizada en Pose Graph SLAM.

---

### 5.1.48. Resumen rápido

- En un grafo de restricciones, los vértices representan variables.
- Las aristas representan mediciones o factores matemáticos.
- Una medición relativa indica cómo debería relacionarse una variable con otra.
- El estado actual permite calcular una medición predicha.
- La diferencia entre predicción y medición produce un residuo.
- En poses 2D deben utilizarse composición e inversión de transformaciones.
- Los ángulos deben normalizarse.
- La covarianza representa incertidumbre.
- La matriz de información representa la fuerza de una restricción.
- El coste ponderado puede escribirse como \(e^T\Omega e\).
- La odometría crea restricciones entre poses consecutivas.
- Un cierre de ciclo conecta poses alejadas y corrige deriva.
- Un prior fija una referencia.
- Sin prior existe libertad gauge.
- El coste global es la suma de los costes locales.
- La optimización busca un compromiso entre medidas ruidosas.
- Cada restricción afecta únicamente a unas pocas variables.
- Esa estructura produce matrices dispersas.
- Los jacobianos indican cómo cambia el error al modificar las variables.
- Una restricción incorrecta puede deformar todo el resultado.

---

### 5.1.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Introduce vértices y aristas antes de añadirles variables, mediciones y funciones de error |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos) | Ayuda a entender que una arista puede almacenar información adicional, aunque una matriz de información es más rica que un peso escalar |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar atributos en vértices y aristas |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Allí una arista representa un movimiento posible; aquí representa una medición que restringe poses |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Permite comparar grafos de configuraciones con grafos de variables estimadas |
| [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos) | Muestra que las aristas pueden tener significado; en este apartado ese significado se convierte además en una función matemática |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal) | Desarrolla cómo minimizar la suma de errores definida por las restricciones |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Presenta el problema de estimar simultáneamente la trayectoria y el mapa |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam) | Aplica directamente los vértices de pose, las restricciones, los residuos y la optimización |
| [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#71-librerías-y-herramientas-de-optimización-de-grafos) | Relaciona estas ecuaciones con implementaciones en bibliotecas especializadas |

---

### 5.1.50. Siguiente lectura recomendada

Después de comprender que las aristas pueden representar restricciones matemáticas, la lectura principal es:

1. [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)  
   Para estudiar cómo se combinan todos los residuos y cómo se actualizan las variables para reducir el coste global.

También resultan útiles:

2. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam)  
   Para situar las restricciones dentro del problema completo de localización y mapeado.

3. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam)  
   Para aplicar la formulación a trayectorias, odometría, observaciones y cierres de ciclo.

4. [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#71-librerías-y-herramientas-de-optimización-de-grafos)  
   Para conocer cómo se representan estas variables y factores en software.

> **Idea de continuidad:**  
> Este apartado ha definido qué error aporta cada arista. El siguiente paso es reunir todos esos errores en una única función y calcular cómo deben modificarse los vértices para reducirla.

---

---

<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

En un problema de estimación intervienen varios elementos que pueden parecer similares, pero que cumplen funciones diferentes:

```text
variable estimada
medición del sensor
predicción del modelo
error o residuo
```

Confundirlos dificulta comprender la optimización en grafos.

La idea fundamental es:

```text
El sensor proporciona una medición.

Las variables actuales permiten predecir
qué debería haber medido el sensor.

La diferencia entre medición y predicción
produce un residuo.

El optimizador modifica las variables
para reducir los residuos.
```

En un grafo de poses:

```text
x₀ ── z₀₁ ──> x₁
```

los símbolos no representan lo mismo:

- \(x_0\) y \(x_1\) son variables estimadas;
- \(z_{01}\) es una medición relativa;
- \(h(x_0,x_1)\) es la predicción del modelo;
- \(e_{01}\) es el residuo de la restricción.

```mermaid
flowchart LR
    A["Variables estimadas x"]
    B["Modelo de medición h(x)"]
    C["Predicción ẑ"]
    D["Sensor"]
    E["Medición z"]
    F["Residuo e"]
    G["Coste"]
    H["Optimización"]

    A --> B
    B --> C
    D --> E
    C --> F
    E --> F
    F --> G
    G --> H
    H --> A

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matemáticas-para-optimización-en-grafos"
```

---

### 5.2.1. Idea central

En estimación, una medición no es la variable que se desea conocer.

Por ejemplo:

```text
Variable:
pose real del robot

Medición:
desplazamiento indicado por la odometría

Predicción:
desplazamiento que implican las poses estimadas

Residuo:
diferencia entre la medición y la predicción
```

La optimización no cambia la medición registrada por el sensor.

Modifica las variables estimadas para que las predicciones sean más compatibles con las mediciones.

---

### 5.2.2. Los cuatro elementos del problema

La estructura mínima de una restricción puede escribirse como:

$$
z = h(x) + \varepsilon
$$

donde:

- \(x\) representa las variables desconocidas;
- \(h(x)\) es el modelo que predice la medición;
- \(z\) es la medición observada;
- \(\varepsilon\) representa ruido y errores no modelados.

A partir de una estimación actual \(\hat x\), se calcula:

$$
\hat z = h(\hat x)
$$

y el residuo:

$$
e = \hat z - z
$$

En variables geométricas, la resta puede sustituirse por una operación específica del espacio de poses.

---

### 5.2.3. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir estado real y estado estimado;
2. identificar las variables de un problema;
3. distinguir una medición absoluta de una relativa;
4. interpretar el ruido de un sensor;
5. definir una función de predicción;
6. calcular una medición predicha;
7. distinguir predicción y pose esperada;
8. calcular un residuo escalar;
9. interpretar un residuo vectorial;
10. separar error de traslación y error angular;
11. normalizar diferencias angulares;
12. diferenciar error verdadero y residuo;
13. interpretar covarianza e información;
14. calcular un error cuadrático;
15. comprender el coste de Mahalanobis;
16. entender cómo intervienen varias mediciones;
17. reconocer la conexión con mínimos cuadrados;
18. identificar errores comunes de modelado;
19. comprender la base matemática de Pose Graph SLAM.

---

### 5.2.4. Variable desconocida

Una variable representa una cantidad que se desea estimar.

Puede ser:

- una posición;
- una orientación;
- una pose completa;
- un landmark;
- una velocidad;
- un sesgo de sensor;
- un parámetro de calibración;
- una transformación entre sensores.

En un pose graph 2D, una variable típica es:

$$
x_i =
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

La variable existe matemáticamente aunque su valor verdadero no sea conocido.

---

### 5.2.5. Estado verdadero y estimación

Conviene distinguir:

```text
x verdadero:
valor físico real, normalmente desconocido

x estimado:
valor que mantiene actualmente el algoritmo
```

Se pueden representar como:

$$
x_i^{\text{verdadero}}
$$

y:

$$
\hat x_i
$$

El algoritmo trabaja con \(\hat x_i\), porque el valor verdadero no está disponible directamente.

En muchos textos se escribe simplemente \(x_i\) para referirse a la variable o a su estimación actual. El contexto determina el significado.

---

### 5.2.6. Error verdadero de una estimación

Si se conociera el estado real, el error de estimación podría escribirse como:

$$
\tilde x_i = \hat x_i - x_i^{\text{verdadero}}
$$

Sin embargo, en SLAM el estado verdadero suele ser desconocido.

Por ello, durante la optimización no puede calcularse directamente ese error.

Lo que sí puede calcularse es la incompatibilidad entre:

- una medición;
- la medición predicha por las variables actuales.

Esa incompatibilidad se denomina **residuo**.

---

### 5.2.7. Estimación inicial

Los algoritmos iterativos comienzan con una estimación inicial:

$$
x^{(0)}
$$

Después generan sucesivas estimaciones:

$$
x^{(1)}, x^{(2)}, x^{(3)}, \ldots
$$

En un problema de poses, la estimación inicial puede proceder de:

- integración de odometría;
- GPS;
- detección visual;
- una configuración conocida;
- la solución del instante anterior;
- una inicialización manual.

La predicción y el residuo cambian cada vez que cambian las variables.

---

### 5.2.8. Medición del sensor

Una medición es un dato observado.

Se suele representar mediante:

$$
z
$$

o, para una relación entre variables:

$$
z_{ij}
$$

Una medición puede proceder de:

- encoders;
- odometría visual;
- lidar;
- IMU;
- GPS;
- cámara;
- sensor de profundidad;
- alineamiento de nubes de puntos;
- reconocimiento de lugares.

Una vez registrada, la medición se considera un dato del problema. El optimizador no la desplaza para que coincida con las variables.

---

### 5.2.9. Medición absoluta

Una medición absoluta relaciona una variable con un sistema de referencia externo.

Ejemplos:

```text
GPS:
posición del robot en coordenadas globales

baliza conocida:
pose del robot respecto a una referencia fija

prior:
valor esperado de una variable
```

Una medición absoluta puede escribirse como:

$$
z_i \approx x_i
$$

Su residuo depende de una sola variable.

---

### 5.2.10. Medición relativa

Una medición relativa relaciona dos variables.

En Pose Graph SLAM:

$$
z_{ij}
$$

describe la transformación desde la pose \(x_i\) hasta la pose \(x_j\).

Por ejemplo:

```text
z₀₁ =
avanzar 3.0 m
desplazarse 0.5 m lateralmente
girar 10°
```

La medición se expresa normalmente en el sistema local de la pose de origen.

---

### 5.2.11. Medición y valor verdadero

Una medición no suele coincidir exactamente con el valor verdadero.

Un modelo sencillo es:

$$
z = z^{\text{verdadero}} + \varepsilon
$$

donde \(\varepsilon\) representa ruido.

Por tanto:

```text
medición ≠ verdad exacta
```

La medición es una observación imperfecta del mundo.

---

### 5.2.12. Ruido de medición

El ruido puede deberse a:

- resolución limitada;
- vibración;
- deslizamiento;
- iluminación;
- cuantización;
- calibración imperfecta;
- temperatura;
- latencia;
- asociación de datos;
- aproximaciones numéricas.

Frecuentemente se utiliza un modelo gaussiano:

$$
\varepsilon \sim \mathcal{N}(0,\Sigma)
$$

Esto significa que el ruido tiene media cero y covarianza \(\Sigma\).

No implica que todos los sensores reales sean perfectamente gaussianos. Es una aproximación matemática útil.

---

### 5.2.13. Incertidumbre de la medición

Dos sensores pueden proporcionar medidas diferentes y tener distinta confianza.

Ejemplo:

```text
Sensor A:
z = 3.00 m
σ = 0.05 m

Sensor B:
z = 3.20 m
σ = 0.80 m
```

La primera medición es mucho más precisa.

La incertidumbre no indica cuánto error contiene exactamente una medida concreta. Indica la dispersión esperada del sensor o del proceso de medición.

---

### 5.2.14. Predicción del modelo

La predicción es el valor que debería observar el sensor si las variables actuales fueran correctas.

Se escribe:

$$
\hat z = h(\hat x)
$$

donde \(h\) es el modelo de medición.

La predicción:

- no procede directamente del sensor;
- se calcula a partir de las variables;
- cambia cuando cambian las variables;
- debe expresarse en el mismo espacio que la medición.

---

### 5.2.15. Función de medición

La función:

$$
h(x)
$$

convierte el estado en una magnitud comparable con el sensor.

Ejemplos:

#### Sensor de posición

$$
h(x_i)=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

#### Distancia a un landmark

$$
h(x_i,l_j)=
\sqrt{(l_{x_j}-p_{x_i})^2+(l_{y_j}-p_{y_i})^2}
$$

#### Pose relativa

$$
h(x_i,x_j)=x_i^{-1}\oplus x_j
$$

Cada tipo de sensor necesita un modelo adecuado.

---

### 5.2.16. Predicción no es simulación arbitraria

La palabra predicción puede confundirse con adivinar un valor futuro.

En este contexto significa:

> Calcular qué medida debería producir el sensor para los valores actuales de las variables.

Puede tratarse de una relación entre estados del pasado.

Por ejemplo, en un pose graph se predice la odometría entre dos poses ya registradas.

---

### 5.2.17. Ejemplo unidimensional

Supongamos dos posiciones estimadas:

$$
\hat x_0=1.0\text{ m}
$$

$$
\hat x_1=4.7\text{ m}
$$

La medición relativa es:

$$
z_{01}=3.5\text{ m}
$$

El modelo es:

$$
h(x_0,x_1)=x_1-x_0
$$

La predicción es:

$$
\hat z_{01}=4.7-1.0=3.7\text{ m}
$$

El residuo es:

$$
e_{01}=3.7-3.5=0.2\text{ m}
$$

---

### 5.2.18. Ejemplo 2D con dos poses

Consideremos:

```text
x₀ estimada:
(1.0 m, 1.0 m, 0°)

x₁ estimada:
(4.2 m, 2.0 m, 18°)

medición z₀₁:
(3.0 m, 0.5 m, 10°)
```

La medición indica dónde debería encontrarse \(x_1\) respecto a \(x_0\).

Las poses actuales producen una relación diferente.

El futuro código del apartado mostrará simultáneamente:

- la medición;
- la predicción;
- el residuo entre ambas.

---

### 5.2.19. Sistemas de referencia

Antes de comparar dos magnitudes deben expresarse en sistemas de referencia compatibles.

La medición relativa:

$$
z_{ij}
$$

suele expresarse en el sistema local de \(x_i\).

La posición global de \(x_j\) no puede compararse directamente con \(z_{ij}\).

Primero debe calcularse la relación relativa predicha:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Entonces medición y predicción pertenecen al mismo espacio.

---

### 5.2.20. Composición de poses

La composición:

$$
x_j=x_i\oplus z_{ij}
$$

permite aplicar una transformación relativa a una pose.

En dos dimensiones:

$$
x_i=
\begin{bmatrix}
x_i\\
y_i\\
\theta_i
\end{bmatrix}
,\qquad
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
$$

y:

$$
x_i\oplus z_{ij}=
\begin{bmatrix}
x_i+\cos\theta_i\Delta x-\sin\theta_i\Delta y\\
y_i+\sin\theta_i\Delta x+\cos\theta_i\Delta y\\
\theta_i+\Delta\theta
\end{bmatrix}
$$

La orientación final debe normalizarse.

---

### 5.2.21. Inversa de una pose

La inversa permite expresar una pose desde el sistema local de otra.

La predicción relativa se calcula con:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Interpretación:

```text
Según las estimaciones actuales,
¿dónde aparece xⱼ vista desde xᵢ?
```

Esta predicción puede compararse con la medición relativa del sensor.

---

### 5.2.22. Medición y pose esperada

La medición relativa puede utilizarse para obtener una pose esperada:

$$
x_j^*=x_i\oplus z_{ij}
$$

Deben distinguirse:

```text
zᵢⱼ:
medición relativa

xⱼ*:
pose global esperada al aplicar la medición

xⱼ:
estimación global actual
```

La comparación principal de una restricción se realiza normalmente entre \(z_{ij}\) y \(\hat z_{ij}\).

La comparación entre \(x_j^*\) y \(x_j\) es muy útil para la representación visual.

---

### 5.2.23. Tabla de conceptos

| Concepto | Símbolo | Procedencia | Cambia al optimizar |
|---|---|---|---|
| Variable estimada | \(\hat x\) | Estado mantenido por el algoritmo | Sí |
| Medición | \(z\) | Sensor o fuente externa | No |
| Predicción | \(\hat z=h(\hat x)\) | Modelo aplicado a las variables | Sí |
| Residuo | \(e\) | Comparación entre predicción y medición | Sí |
| Covarianza | \(\Sigma\) | Modelo de incertidumbre | Normalmente no |
| Información | \(\Omega=\Sigma^{-1}\) | Peso de la medición | Normalmente no |

Esta tabla resume el flujo del problema.

---

### 5.2.24. Definición de residuo

En un caso euclídeo sencillo:

$$
e=z_{\text{predicha}}-z_{\text{medida}}
$$

o:

$$
e=h(x)-z
$$

Algunos textos utilizan el signo contrario:

$$
e=z-h(x)
$$

Ambas convenciones pueden ser válidas si se utilizan de forma coherente.

En un coste cuadrático, cambiar el signo de todo el residuo no cambia el valor:

$$
(-e)^T\Omega(-e)=e^T\Omega e
$$

---

### 5.2.25. El signo del residuo

Aunque el coste cuadrático no cambia con el signo global, la convención afecta a:

- los jacobianos;
- las ecuaciones de actualización;
- la interpretación de las flechas;
- la depuración del código.

Por ello debe documentarse claramente si se utiliza:

```text
predicción - medición
```

o:

```text
medición - predicción
```

No deben mezclarse ambas convenciones dentro del mismo algoritmo.

---

### 5.2.26. Residuo en SE(2)

En poses 2D no siempre es adecuado restar directamente los vectores.

Una formulación habitual es:

$$
e_{ij}=z_{ij}^{-1}\oplus
\left(x_i^{-1}\oplus x_j\right)
$$

Primero se calcula la predicción:

$$
\hat z_{ij}=x_i^{-1}\oplus x_j
$$

Después se expresa la discrepancia entre medición y predicción como otra transformación.

Finalmente se convierte a un vector:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

---

### 5.2.27. Error de traslación

Las primeras componentes del residuo representan discrepancias traslacionales:

$$
e_t=
\begin{bmatrix}
e_x\\
e_y
\end{bmatrix}
$$

Su norma es:

$$
\lVert e_t\rVert=
\sqrt{e_x^2+e_y^2}
$$

En una figura puede representarse mediante una flecha entre:

- el extremo de la medición;
- el extremo de la predicción.

La dirección de la flecha depende de la convención de residuo elegida.

---

### 5.2.28. Error angular

La componente angular representa la diferencia de orientación:

$$
e_\theta
$$

Puede visualizarse como un arco entre:

- la orientación predicha;
- la orientación medida.

No debe tratarse como una diferencia lineal sin considerar la periodicidad.

---

### 5.2.29. Normalización angular

Los ángulos equivalentes difieren en múltiplos de \(2\pi\).

Por ello se utiliza una función de normalización:

$$
\operatorname{wrap}(\theta)
\in[-\pi,\pi)
$$

Ejemplo:

```text
predicción = 179°
medición   = -179°
```

La resta directa produce:

```text
358°
```

pero el residuo angular correcto es aproximadamente:

```text
-2°
```

---

### 5.2.30. Residuo frente a error verdadero

En conversación informal se utiliza a menudo la palabra “error” para referirse al residuo.

Matemáticamente conviene distinguir:

```text
error verdadero:
diferencia entre estimación y estado real

residuo:
diferencia entre medición y predicción
```

El error verdadero suele ser desconocido.

El residuo sí puede calcularse durante la optimización.

Reducir residuos suele mejorar la estimación, pero un residuo pequeño no garantiza por sí solo que el estado sea verdadero si el modelo o las mediciones son incorrectos.

---

### 5.2.31. Error visual y residuo matemático

Para explicar una restricción puede dibujarse:

```text
pose esperada → pose actual
```

Ese vector global es intuitivo.

Sin embargo, el residuo matemático puede estar expresado en:

- el sistema local de la medición;
- el espacio tangente de \(SE(2)\);
- coordenadas normalizadas;
- unidades ponderadas.

Por ello:

```text
flecha visual de error
```

y:

```text
vector utilizado en el coste
```

pueden no tener exactamente las mismas componentes.

Deben etiquetarse correctamente.

---

### 5.2.32. Residuo escalar

Algunos sensores producen una única magnitud.

Ejemplo: distancia a un landmark.

$$
z_{ij}=d_{ij}
$$

La predicción puede ser:

$$
\hat z_{ij}=
\sqrt{(l_x-p_x)^2+(l_y-p_y)^2}
$$

El residuo es escalar:

$$
e_{ij}=\hat z_{ij}-z_{ij}
$$

---

### 5.2.33. Residuo vectorial

Otros sensores producen varias componentes.

Una medición de pose relativa 2D produce:

$$
z_{ij}=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
$$

El residuo correspondiente es:

$$
e_{ij}=
\begin{bmatrix}
e_x\\
e_y\\
e_\theta
\end{bmatrix}
$$

Cada componente puede tener:

- una unidad distinta;
- una escala distinta;
- una incertidumbre distinta.

---

### 5.2.34. El problema de las unidades

No es correcto sumar sin más:

```text
metros² + metros² + radianes²
```

porque traslación y rotación representan magnitudes diferentes.

El error cuadrático sin ponderar:

$$
e^Te
$$

puede resultar útil como indicador simple, pero depende de:

- las unidades;
- la escala;
- la parametrización.

La matriz de información permite ponderar cada componente.

---

### 5.2.35. Covarianza

La covarianza de una medición vectorial puede representarse como:

$$
\Sigma=
\begin{bmatrix}
\sigma_x^2 & \sigma_{xy} & \sigma_{x\theta}\\
\sigma_{xy} & \sigma_y^2 & \sigma_{y\theta}\\
\sigma_{x\theta} & \sigma_{y\theta} & \sigma_\theta^2
\end{bmatrix}
$$

La diagonal contiene varianzas.

Los términos fuera de la diagonal contienen correlaciones.

Una aproximación sencilla utiliza una matriz diagonal cuando se supone independencia entre componentes.

---

### 5.2.36. Matriz de información

La matriz de información es:

$$
\Omega=\Sigma^{-1}
$$

Interpreta la confianza de forma inversa:

```text
incertidumbre pequeña
→ información grande
→ mayor penalización

incertidumbre grande
→ información pequeña
→ menor penalización
```

La información permite comparar residuos teniendo en cuenta la precisión esperada.

---

### 5.2.37. Error cuadrático

Para un residuo escalar:

$$
E=e^2
$$

Para un residuo vectorial:

$$
E=e^Te
$$

Elevar al cuadrado:

- evita que errores positivos y negativos se cancelen;
- penaliza más las discrepancias grandes;
- produce una función diferenciable en muchos casos.

Esta es la base de los mínimos cuadrados.

---

### 5.2.38. Error ponderado

El coste ponderado de una medición es:

$$
E=e^T\Omega e
$$

Este valor también se denomina distancia de Mahalanobis al cuadrado.

No solo mide el tamaño geométrico del residuo.

Mide su tamaño en relación con la incertidumbre del sensor.

---

### 5.2.39. Interpretación probabilística

Bajo un modelo gaussiano:

$$
z\sim\mathcal{N}(h(x),\Sigma)
$$

la probabilidad de una medición disminuye al aumentar:

$$
e^T\Sigma^{-1}e
$$

Maximizar la probabilidad de las mediciones conduce, salvo términos constantes, a minimizar:

$$
e^T\Omega e
$$

Esta relación conecta:

- estimación estadística;
- máxima verosimilitud;
- mínimos cuadrados ponderados;
- optimización en grafos.

---

### 5.2.40. Varias mediciones

Un problema real contiene muchas mediciones:

$$
z_1,z_2,\ldots,z_m
$$

Cada una produce una predicción:

$$
\hat z_k=h_k(x)
$$

y un residuo:

$$
e_k=h_k(x)-z_k
$$

El coste global se construye sumando sus contribuciones:

$$
F(x)=
\sum_{k=1}^{m}
e_k(x)^T\Omega_k e_k(x)
$$

Cada arista del grafo aporta uno de estos términos.

---

### 5.2.41. Mediciones incompatibles

Con ruido, dos mediciones pueden no admitir una solución que las satisfaga exactamente.

Ejemplo:

```text
medición A:
x₁ - x₀ = 3.0 m

medición B:
x₁ - x₀ = 3.2 m
```

No puede cumplirse simultáneamente:

```text
3.0 m y 3.2 m
```

La solución dependerá de:

- la incertidumbre de A;
- la incertidumbre de B;
- otras restricciones;
- la estructura global del problema.

La optimización busca un compromiso.

---

### 5.2.42. Error local y estado global

Una medición suele depender de pocas variables.

Por ejemplo:

$$
e_{ij}=e(x_i,x_j)
$$

El residuo es local porque solo utiliza \(x_i\) y \(x_j\).

Sin embargo, modificar una pose puede afectar a varias restricciones conectadas a ella.

Por tanto:

```text
residuo local
→ contribución local al coste
→ efecto global sobre la solución
```

Esta propiedad explica la estructura dispersa de Graph SLAM.

---

### 5.2.43. El residuo como función de las variables

El residuo no es un número fijo.

Es una función:

$$
e(x)
$$

Cuando cambia la estimación:

$$
x\rightarrow x+\Delta x
$$

también cambian:

$$
\hat z=h(x)
$$

$$
e=h(x)-z
$$

$$
E=e^T\Omega e
$$

La optimización busca una modificación \(\Delta x\) que reduzca el coste.

---

### 5.2.44. Linealización y jacobianos

Cuando \(h(x)\) es no lineal, se aproxima alrededor de la estimación actual:

$$
e(x+\Delta x)
\approx
e(x)+J\Delta x
$$

donde:

$$
J=
\frac{\partial e}{\partial x}
$$

El jacobiano indica la sensibilidad del residuo respecto a las variables.

Para una restricción entre dos poses suelen aparecer dos bloques:

$$
J_i=
\frac{\partial e_{ij}}{\partial x_i}
$$

$$
J_j=
\frac{\partial e_{ij}}{\partial x_j}
$$

Esta linealización será importante al estudiar mínimos cuadrados y algoritmos como Gauss-Newton.

---

### 5.2.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `02_medicion_prediccion_error.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/02_medicion_prediccion_error.py)

El ejemplo diferencia explícitamente cuatro elementos:

```text
variable estimada
medición del sensor
predicción del modelo
residuo
```

El grafo contiene dos variables de pose y una medición relativa:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

La pose `x0` queda fijada por un prior, mientras que `x1` puede modificarse.

La medición `z01` permanece constante durante toda la demostración. Cuando cambia `x1`, el programa vuelve a calcular:

```text
predicción z_hat01
residuo e01
error traslacional
error angular
coste ponderado E01
```

Los datos deterministas del ejemplo son:

```python
MEDICION_Z01 = np.array([3.0, 0.4, radians(15.0)], dtype=float)
SIGMAS_Z01 = np.array([0.18, 0.28, radians(4.0)], dtype=float)


```

Por tanto:

```text
x0 estimada       = (1.000 m, 1.000 m, 25.000°)
x1 inicial        = (4.200 m, 3.000 m, 48.000°)
medición z01      = (3.000 m, 0.400 m, 15.000°)
sigmas z01        = (0.180 m, 0.280 m, 4.000°)
```

#### Normalización angular

Los ángulos se normalizan al intervalo:

$$
[-\pi,\pi)
$$

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    return (float(angulo) + pi) % (2.0 * pi) - pi
```

Esta operación evita interpretar como grande una diferencia que atraviesa el límite entre $-\pi$ y $\pi$.

Por ejemplo:

```text
358° → -2°
```

#### Conversión de una pose a una matriz de SE(2)

Una pose plana se representa como:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

La función siguiente la convierte en una matriz homogénea:

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError("Una pose SE(2) debe contener exactamente tres valores.")

    x, y, theta = pose
    c = cos(theta)
    s = sin(theta)

    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

La matriz resultante es:

$$
T(x)=
\begin{bmatrix}
\cos\theta & -\sin\theta & p_x\\
\sin\theta & \cos\theta & p_y\\
0 & 0 & 1
\end{bmatrix}
$$

La función comprueba que la pose contenga exactamente tres valores.

#### Conversión de una matriz a una pose

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea SE(2) en una pose (x, y, theta)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener dimensiones 3x3.")

    if not np.allclose(matriz[2], np.array([0.0, 0.0, 1.0]), atol=1e-10):
        raise ValueError("La última fila no corresponde a una transformación SE(2).")

    theta = atan2(matriz[1, 0], matriz[0, 0])

    return np.array(
        [
            matriz[0, 2],
            matriz[1, 2],
            normalizar_angulo(theta),
        ],
        dtype=float,
    )
```

Esta función:

- comprueba que la matriz tenga dimensiones $3\times3$;
- valida la última fila homogénea;
- recupera la orientación mediante `atan2`;
- normaliza el ángulo obtenido.

#### Composición de poses

La composición:

$$
x_c=x_a\oplus x_b
$$

se implementa mediante multiplicación de matrices homogéneas:

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante matrices homogéneas."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

En el ejemplo se utiliza para transformar la medición local `z01` en una pose global esperada.

#### Inversa de una pose

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose plana."""

    return matriz_a_pose_se2(np.linalg.inv(pose_a_matriz_se2(pose)))
```

La inversa permite cambiar el sistema de referencia desde el que se expresa una transformación.

#### Predicción relativa

La predicción responde a la pregunta:

> Según los valores actuales de `x0` y `x1`, ¿qué transformación relativa debería haber medido el sensor?

La expresión utilizada es:

$$
\hat z_{01}=x_0^{-1}\oplus x_1
$$

```python
def calcular_prediccion_relativa(pose_i, pose_j):
    """Calcula la medición que predicen las poses actuales: xi^-1 ⊕ xj."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

Con la estimación inicial se obtiene aproximadamente:

```text
z_hat01 = (3.745 m, 0.460 m, 23.000°)
```

Esta predicción procede de las variables y del modelo. No procede directamente del sensor.

#### Pose global esperada

La medición relativa puede aplicarse sobre `x0` para obtener una pose global esperada:

$$
x_1^*=x_0\oplus z_{01}
$$

```python
def calcular_pose_esperada(pose_i, medicion_relativa):
    """Convierte la medición relativa en una pose global esperada."""

    return componer_poses_se2(pose_i, medicion_relativa)
```

El resultado del ejemplo es:

```text
x1* = (3.550 m, 2.630 m, 40.000°)
```

Deben distinguirse:

```text
z01:
transformación relativa proporcionada por el sensor

x1*:
pose global esperada al aplicar z01 sobre x0
```

#### Residuo en SE(2)

La medición y la predicción se comparan mediante:

$$
e_{01}
=
z_{01}^{-1}
\oplus
\hat z_{01}
$$

```python
def calcular_residuo_se2(medicion, prediccion):
    """Calcula el residuo geométrico z^-1 ⊕ z_hat."""

    residuo = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

El residuo inicial es aproximadamente:

```text
e01 = (0.736 m, -0.135 m, 8.000°)
```

Los componentes traslacionales están expresados en el marco geométrico de la restricción, por lo que no coinciden necesariamente con una resta directa de posiciones globales.

#### Error visual global

Para representar la diferencia de forma intuitiva se calcula también un error global entre la pose esperada y la estimada:

```python
def calcular_error_visual_global(pose_esperada, pose_estimada):
    """Calcula una diferencia global intuitiva para la representación."""

    pose_esperada = np.asarray(pose_esperada, dtype=float)
    pose_estimada = np.asarray(pose_estimada, dtype=float)

    return np.array(
        [
            pose_estimada[0] - pose_esperada[0],
            pose_estimada[1] - pose_esperada[1],
            normalizar_angulo(pose_estimada[2] - pose_esperada[2]),
        ],
        dtype=float,
    )
```

El resultado inicial es:

```text
Δx = 0.650 m
Δy = 0.370 m
Δθ = 8.000°
```

Este valor se utiliza para dibujar la flecha roja entre ambas poses.

El coste matemático, sin embargo, utiliza el residuo calculado en $SE(2)$.

#### Magnitud del error traslacional

```python
def calcular_error_traslacional(error_visual):
    """Devuelve la norma euclídea del error visual de posición."""

    error_visual = np.asarray(error_visual, dtype=float)

    if error_visual.shape != (3,):
        raise ValueError("El error visual debe tener tres componentes.")

    return float(np.linalg.norm(error_visual[:2]))
```

La función calcula:

$$
\lVert \Delta p\rVert
=
\sqrt{\Delta x^2+\Delta y^2}
$$

Para la estimación inicial:

```text
||Δp|| = 0.747851 m
```

#### Magnitud del error angular

```python
def calcular_error_angular(error_visual):
    """Devuelve la magnitud angular normalizada del error visual."""

    error_visual = np.asarray(error_visual, dtype=float)

    if error_visual.shape != (3,):
        raise ValueError("El error visual debe tener tres componentes.")

    return abs(normalizar_angulo(error_visual[2]))
```

El error angular inicial es:

```text
|Δθ| = 8.000°
```

La función normaliza primero la diferencia para respetar la periodicidad de los ángulos.

#### Matriz de covarianza

Las desviaciones estándar se convierten en una covarianza diagonal:

$$
\Sigma_{01}=
\begin{bmatrix}
\sigma_x^2 & 0 & 0\\
0 & \sigma_y^2 & 0\\
0 & 0 & \sigma_\theta^2
\end{bmatrix}
$$

```python
def crear_covarianza(sigmas):
    """Crea una covarianza diagonal desde desviaciones estándar positivas."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")

    if not np.all(np.isfinite(sigmas)):
        raise ValueError("Las desviaciones estándar deben ser finitas.")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return np.diag(sigmas**2)
```

La función exige que las desviaciones estándar:

- formen un vector de tres componentes;
- sean finitas;
- sean estrictamente positivas.

La covarianza utilizada es aproximadamente:

```text
Σ01 =
[[0.032400, 0.000000, 0.000000],
 [0.000000, 0.078400, 0.000000],
 [0.000000, 0.000000, 0.004874]]
```

La componente angular está expresada en radianes cuadrados.

#### Matriz de información

La matriz de información es la inversa de la covarianza:

$$
\Omega_{01}=\Sigma_{01}^{-1}
$$

```python
def calcular_matriz_informacion(covarianza):
    """Calcula Ω = Σ^-1 tras validar la covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener dimensiones 3x3.")

    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")

    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")

    autovalores = np.linalg.eigvalsh(covarianza)

    if np.any(autovalores <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

Antes de invertirla se comprueba que:

- tenga dimensiones $3\times3$;
- contenga valores finitos;
- sea simétrica;
- sea definida positiva.

Para el ejemplo:

```text
diag(Ω01) ≈
(30.864198, 12.755102, 205.175397)
```

La orientación recibe un peso elevado porque su desviación estándar es pequeña.

#### Error cuadrático sin ponderar

```python
def calcular_error_cuadratico(residuo):
    """Calcula el error cuadrático sin ponderar e^T e."""

    residuo = np.asarray(residuo, dtype=float)

    if residuo.shape != (3,):
        raise ValueError("El residuo debe tener tres componentes.")

    return float(residuo.T @ residuo)
```

La expresión es:

$$
\lVert e_{01}\rVert^2
=
e_{01}^Te_{01}
$$

El resultado inicial es:

```text
||e01||² = 0.578777
```

Este valor no tiene todavía en cuenta la diferente incertidumbre de cada componente.

#### Contribución ponderada de cada componente

```python
def calcular_contribuciones_ponderadas(residuo, informacion):
    """Calcula la contribución de cada componente para una Ω diagonal."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)

    if residuo.shape != (3,) or informacion.shape != (3, 3):
        raise ValueError("Dimensiones incompatibles para calcular contribuciones.")

    if not np.allclose(informacion, np.diag(np.diag(informacion)), atol=1e-12):
        raise ValueError(
            "La descomposición por componentes requiere una matriz diagonal."
        )

    return residuo**2 * np.diag(informacion)
```

Como la matriz de información del ejemplo es diagonal, el coste puede separarse en:

$$
E_{01}
=
\Omega_xe_x^2
+
\Omega_ye_y^2
+
\Omega_\theta e_\theta^2
$$

Las contribuciones iniciales son aproximadamente:

```text
componente x       = 16.701405
componente y       = 0.231583
componente angular = 4.000000
```

Su suma produce el coste total:

```text
20.932988
```

Esta descomposición muestra que una componente pequeña puede ser importante si el sensor declara una incertidumbre muy baja.

#### Coste ponderado

```python
def calcular_error_ponderado(residuo, informacion):
    """Calcula el coste de Mahalanobis e^T Ω e."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)

    if residuo.shape != (3,) or informacion.shape != (3, 3):
        raise ValueError("Dimensiones incompatibles para calcular el coste.")

    return float(residuo.T @ informacion @ residuo)
```

El coste de Mahalanobis es:

$$
E_{01}
=
e_{01}^T
\Omega_{01}
e_{01}
$$

En la estimación inicial:

```text
E01 = 20.932988
```

En el estado compatible:

```text
E01 ≈ 0
```

#### Creación del grafo

```python
def crear_grafo_medicion_prediccion():
    """Crea dos variables de pose y una medición relativa de odometría."""

    covarianza = crear_covarianza(SIGMAS_Z01)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.DiGraph()
    graph.graph["name"] = "Variables, medición, predicción y error"
    graph.graph["convention"] = "residual = measurement^-1 ⊕ prediction"
    graph.graph["prior"] = {
        "node": "x0",
        "mean": POSE_X0.copy(),
        "fixed": True,
        "source": "referencia_global",
    }

    graph.add_node(
        "x0",
        variable_type="pose_se2",
        estimate=POSE_X0.copy(),
        fixed=True,
        label="x0",
        description="Variable de pose de origen fijada por un prior.",
    )
    graph.add_node(
        "x1",
        variable_type="pose_se2",
        estimate=POSE_X1_INICIAL.copy(),
        fixed=False,
        label="x1",
        description="Variable estimada que cambia durante la demostración.",
    )

    graph.add_edge(
        "x0",
        "x1",
        relation="medicion_relativa",
        sensor="odometria",
        measurement=MEDICION_Z01.copy(),
        frame="x0",
        sigmas=SIGMAS_Z01.copy(),
        covariance=covarianza,
        information=informacion,
        immutable_measurement=True,
    )

    return graph
```

El grafo es un `nx.DiGraph` con dos nodos.

El nodo `x0` almacena:

```text
tipo de variable = pose_se2
estimación        = POSE_X0
fixed             = True
```

El nodo `x1` almacena:

```text
tipo de variable = pose_se2
estimación        = POSE_X1_INICIAL
fixed             = False
```

La arista `x0 → x1` almacena:

```text
relation              = medicion_relativa
sensor                = odometria
measurement           = MEDICION_Z01
frame                 = x0
sigmas                = SIGMAS_Z01
covariance            = Σ01
information           = Ω01
immutable_measurement = True
```

El atributo `immutable_measurement` expresa la idea central del apartado:

> La medición queda fija; son las variables estimadas las que pueden cambiar.

#### Evaluación del modelo de medición

```python
def evaluar_modelo_medicion(graph, pose_x1):
    """Calcula predicción, residuo, incertidumbre y costes para una estimación."""

    if not graph.has_edge("x0", "x1"):
        raise ValueError("El grafo debe contener la medición dirigida x0→x1.")

    pose_x0 = np.asarray(graph.nodes["x0"]["estimate"], dtype=float)
    pose_x1 = np.asarray(pose_x1, dtype=float)
    edge = graph.edges["x0", "x1"]

    medicion = np.asarray(edge["measurement"], dtype=float)
    covarianza = np.asarray(edge["covariance"], dtype=float)
    informacion = np.asarray(edge["information"], dtype=float)
    sigmas = np.asarray(edge["sigmas"], dtype=float)

    prediccion = calcular_prediccion_relativa(pose_x0, pose_x1)
    pose_esperada = calcular_pose_esperada(pose_x0, medicion)
    residuo = calcular_residuo_se2(medicion, prediccion)
    error_visual = calcular_error_visual_global(pose_esperada, pose_x1)
    contribuciones = calcular_contribuciones_ponderadas(residuo, informacion)

    return {
        "pose_x0": pose_x0.copy(),
        "pose_x1": pose_x1.copy(),
        "pose_x1_esperada": pose_esperada,
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "residual": residuo,
        "visual_error": error_visual,
        "translation_error": calcular_error_traslacional(error_visual),
        "angular_error": calcular_error_angular(error_visual),
        "covariance": covarianza.copy(),
        "information": informacion.copy(),
        "sigmas": sigmas.copy(),
        "contributions": contribuciones,
        "unweighted_error": calcular_error_cuadratico(residuo),
        "weighted_error": calcular_error_ponderado(residuo, informacion),
    }
```

Esta función reúne todos los cálculos del apartado.

Para una estimación concreta de `x1`:

1. recupera `x0` y los atributos de la arista;
2. calcula la predicción relativa;
3. calcula la pose global esperada;
4. calcula el residuo en $SE(2)$;
5. calcula el error visual global;
6. obtiene el error traslacional;
7. obtiene el error angular;
8. calcula las contribuciones ponderadas;
9. calcula el error cuadrático;
10. calcula el coste ponderado.

La función devuelve un diccionario que mantiene claramente separados:

```text
measurement
prediction
residual
visual_error
translation_error
angular_error
covariance
information
contributions
unweighted_error
weighted_error
```

#### Interpolación entre estimaciones

```python
def interpolar_pose(pose_inicial, pose_final, alpha):
    """Interpola posición y orientación por el camino angular más corto."""

    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer al intervalo [0, 1].")

    pose_inicial = np.asarray(pose_inicial, dtype=float)
    pose_final = np.asarray(pose_final, dtype=float)

    delta_theta = normalizar_angulo(pose_final[2] - pose_inicial[2])

    return np.array(
        [
            (1.0 - alpha) * pose_inicial[0] + alpha * pose_final[0],
            (1.0 - alpha) * pose_inicial[1] + alpha * pose_final[1],
            normalizar_angulo(pose_inicial[2] + alpha * delta_theta),
        ],
        dtype=float,
    )
```

La traslación se interpola linealmente.

La orientación sigue el camino angular normalizado más corto.

Esto permite modificar progresivamente `x1` sin provocar saltos artificiales en el ángulo.

#### Estimaciones de comparación

```python
def crear_estimaciones_comparacion(pose_inicial, pose_esperada):
    """Crea cuatro estimaciones para comparar predicción y residuo."""

    alphas = (0.0, 0.38, 0.72, 1.0)
    labels = (
        "A · estimación inicial",
        "B · estimación intermedia",
        "C · estimación cercana",
        "D · estimación compatible",
    )

    return [
        {
            "label": label,
            "alpha": alpha,
            "pose": interpolar_pose(pose_inicial, pose_esperada, alpha),
        }
        for label, alpha in zip(labels, alphas)
    ]
```

El programa crea cuatro estados principales:

```text
A · estimación inicial
B · estimación intermedia
C · estimación cercana
D · estimación compatible
```

Para cada estado se vuelve a ejecutar `evaluar_modelo_medicion()`.

La medición no cambia, pero sí cambian:

```text
x1
z_hat01
e01
E01
```

#### Recalculado durante la corrección

La parte central del experimento modifica `x1` en varios pasos:

```python
for index in range(1, correction_steps + 1):
    alpha = index / correction_steps
    current_pose = interpolar_pose(
        POSE_X1_INICIAL,
        expected_pose,
        alpha,
    )
    evaluation = evaluar_modelo_medicion(
        graph,
        current_pose,
    )

    add(
        evaluation,
        "correction",
        (
            f"Cambio de la variable x1: paso {index}/{correction_steps}. "
            "La medición sigue fija y el coste disminuye."
        ),
        correction_alpha=alpha,
        show_measurement=True,
        show_prediction=True,
        show_residual=True,
        show_cost=True,
    )
```

En cada paso se calcula una nueva estimación y se evalúa nuevamente el modelo.

El proceso conceptual es:

```text
x1 cambia
→ cambia h(x0, x1)
→ cambia z_hat01
→ cambia e01
→ cambia E01
```

#### Validación de las transformaciones

```python
def validar_transformaciones():
    """Comprueba composición, inversión, marcos locales y wrap angular."""

    identity = np.zeros(3, dtype=float)
    test_pose = np.array([2.0, -1.0, radians(37.0)], dtype=float)

    if not np.allclose(componer_poses_se2(identity, test_pose), test_pose):
        raise ValueError("La identidad por la izquierda no se cumple.")

    if not np.allclose(componer_poses_se2(test_pose, identity), test_pose):
        raise ValueError("La identidad por la derecha no se cumple.")

    inverse_composition = componer_poses_se2(
        test_pose,
        invertir_pose_se2(test_pose),
    )

    if not np.allclose(inverse_composition, identity, atol=1e-10):
        raise ValueError("La pose compuesta con su inversa no da la identidad.")

    if not np.isclose(degrees(normalizar_angulo(radians(358.0))), -2.0):
        raise ValueError("La normalización de 358° debe producir -2°.")

    recovered = matriz_a_pose_se2(pose_a_matriz_se2(test_pose))

    if not np.allclose(recovered, test_pose, atol=1e-10):
        raise ValueError("La conversión pose↔matriz no es reversible.")
```

Se comprueba que:

- la pose identidad funcione por ambos lados;
- una pose compuesta con su inversa produzca la identidad;
- `358°` se normalice como `-2°`;
- la conversión pose → matriz → pose sea reversible.

#### Validación del grafo

```python
def validar_grafo(graph):
    """Valida variables, medición, marco, covarianza e información."""

    if not isinstance(graph, nx.DiGraph):
        raise TypeError("El ejemplo debe utilizar un nx.DiGraph.")

    if set(graph.nodes()) != {"x0", "x1"}:
        raise ValueError("El grafo debe contener exactamente x0 y x1.")

    if not graph.has_edge("x0", "x1"):
        raise ValueError("Debe existir la medición dirigida x0→x1.")

    if not graph.nodes["x0"].get("fixed", False):
        raise ValueError("x0 debe estar fijada por un prior.")

    if graph.nodes["x1"].get("fixed", False):
        raise ValueError("x1 debe ser una variable modificable.")

    edge = graph.edges["x0", "x1"]

    required = {
        "measurement",
        "frame",
        "sensor",
        "sigmas",
        "covariance",
        "information",
        "immutable_measurement",
    }
    missing = required.difference(edge)

    if missing:
        raise ValueError(f"Faltan atributos de la medición: {sorted(missing)}")

    if edge["frame"] != "x0":
        raise ValueError("La medición debe estar expresada en el marco x0.")

    if not edge["immutable_measurement"]:
        raise ValueError("La medición debe permanecer fija durante el ejemplo.")

    covariance = np.asarray(edge["covariance"], dtype=float)
    information = np.asarray(edge["information"], dtype=float)

    if not np.allclose(covariance @ information, np.eye(3), atol=1e-10):
        raise ValueError("ΣΩ debe ser aproximadamente la identidad.")
```

La función exige:

- un `nx.DiGraph`;
- exactamente los nodos `x0` y `x1`;
- la arista dirigida `x0 → x1`;
- `x0` fija;
- `x1` modificable;
- medición, marco, sensor, sigmas, covarianza e información;
- una medición marcada como inmutable;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

#### Validación de los resultados

```python
def validar_resultados(graph, result):
    """Comprueba la diferencia conceptual y la reducción del coste."""

    initial = result["initial"]
    final = result["final"]
    expected = result["expected_pose"]
    edge = graph.edges["x0", "x1"]

    measurement_before = np.asarray(edge["measurement"], dtype=float).copy()

    if initial["weighted_error"] <= 0.0:
        raise ValueError("El coste inicial debe ser positivo.")

    if initial["translation_error"] <= 0.0:
        raise ValueError("Debe existir un error traslacional visible.")

    if initial["angular_error"] <= 0.0:
        raise ValueError("Debe existir un error angular visible.")

    if np.allclose(initial["measurement"], initial["prediction"]):
        raise ValueError("Medición y predicción iniciales deben ser distintas.")

    if not np.allclose(final["measurement"], final["prediction"], atol=1e-10):
        raise ValueError("Medición y predicción finales deben coincidir.")

    if not np.allclose(final["residual"], np.zeros(3), atol=1e-10):
        raise ValueError("El residuo final debe ser aproximadamente cero.")

    if final["weighted_error"] > 1e-16:
        raise ValueError("El coste final debe ser aproximadamente cero.")

    if initial["weighted_error"] <= final["weighted_error"]:
        raise ValueError("La corrección debe reducir estrictamente el coste.")

    if not np.isclose(
        np.sum(initial["contributions"]),
        initial["weighted_error"],
        atol=1e-10,
    ):
        raise ValueError("Las contribuciones no suman el coste ponderado.")

    if len(result["states"]) < 50:
        raise ValueError("La animación debe contener al menos 50 estados.")

    measurement_after = np.asarray(edge["measurement"], dtype=float)

    if not np.array_equal(measurement_before, measurement_after):
        raise ValueError("La medición cambió durante la generación de estados.")

    graph.nodes["x1"]["initial_estimate"] = POSE_X1_INICIAL.copy()
    graph.nodes["x1"]["estimate"] = expected.copy()
    graph.nodes["x1"]["final_estimate"] = expected.copy()

    edge["initial_prediction"] = initial["prediction"].copy()
    edge["initial_residual"] = initial["residual"].copy()
    edge["initial_weighted_error"] = initial["weighted_error"]
    edge["final_prediction"] = final["prediction"].copy()
    edge["final_residual"] = final["residual"].copy()
    edge["final_weighted_error"] = final["weighted_error"]
```

La validación final comprueba que:

- el coste inicial sea positivo;
- exista un error traslacional visible;
- exista un error angular visible;
- medición y predicción iniciales sean diferentes;
- medición y predicción finales coincidan;
- el residuo final sea aproximadamente cero;
- el coste final sea aproximadamente cero;
- la corrección reduzca estrictamente el coste;
- las contribuciones individuales sumen el coste total;
- existan al menos 50 estados didácticos;
- la medición no cambie al generar esos estados.

Los principales resultados son:

| Magnitud | Valor |
|---|---:|
| Variables de pose | 2 |
| Mediciones relativas | 1 |
| Prior | 1 |
| Estados de la demostración | 57 |
| Pose inicial `x1` | `(4.200 m, 3.000 m, 48.000°)` |
| Pose esperada `x1*` | `(3.550 m, 2.630 m, 40.000°)` |
| Predicción inicial | `(3.745 m, 0.460 m, 23.000°)` |
| Residuo inicial | `(0.736 m, -0.135 m, 8.000°)` |
| Error visual traslacional | `0.747851 m` |
| Error visual angular | `8.000°` |
| Error sin ponderar | `0.578777` |
| Coste ponderado inicial | `20.932988` |
| Coste ponderado final | `≈ 0` |

---

### 5.2.46. Resultado visual

![Variables, medición, predicción y error](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/02_medicion_prediccion_error.png)

La imagen muestra el estado final de la demostración y resume la relación entre variables, medición, predicción y residuo.

En el panel geométrico central aparecen:

- `x0`, que permanece fijada;
- la posición inicial histórica de `x1`, dibujada con línea discontinua;
- la estimación final de `x1`;
- la pose esperada producida por la medición;
- la flecha verde de la medición `z01`;
- la flecha morada de la predicción `z_hat01`;
- la elipse asociada a la incertidumbre.

En el estado final, la medición y la predicción se superponen porque:

```text
x1 = x0 ⊕ z01
```

Por tanto:

```text
z_hat01 ≈ z01
e01 ≈ 0
E01 ≈ 0
```

El panel derecho muestra dos representaciones complementarias.

La primera es el grafo:

```text
prior → x0 ── z01, Σ01, Ω01 ──> x1
```

La segunda es el flujo de cálculo:

```text
variables
→ modelo
→ predicción
→ comparación con la medición
→ residuo
→ ponderación
→ coste
```

Las tarjetas inferiores permiten comparar directamente:

- el valor actual de `x1`;
- la medición fija;
- la predicción calculada;
- el residuo;
- el coste ponderado.

La imagen conserva también el coste inicial para recordar que el estado final procede de una estimación que inicialmente no era compatible con la medición.

---

### 5.2.47. Vídeo o demostración visual

[02_medicion_prediccion_error.webm](https://github.com/user-attachments/assets/5467403f-bef3-4da7-b191-ae0f7809e60d)

El vídeo recoge la demostración completa desde la aparición de las variables hasta la transición hacia Pose Graph SLAM.

La animación comienza presentando `x0` y `x1` como variables estimadas.

A continuación aparece la medición fija del sensor:

```text
z01 = (3.000 m, 0.400 m, 15.000°)
```

Se destaca que esta medición está expresada en los ejes locales de `x0`, cuya orientación es `25°`. Por ello, el desplazamiento relativo debe rotarse para obtener una pose global esperada.

Después se calcula:


$$
x_1^*=x_0\oplus z_{01}
$$


y se muestra la diferencia entre:

```text
medición z01:
dato registrado por el sensor

predicción z_hat01:
valor calculado por h(x0, x1)
```

La predicción se obtiene mediante:


$$
\hat z_{01}
=
x_0^{-1}
\oplus
x_1
$$


La animación muestra progresivamente:

1. las dos variables estimadas;
2. la diferencia entre estado físico y estimación;
3. la medición fija del sensor;
4. el sistema local de `x0`;
5. la transformación de la medida al sistema global;
6. la pose esperada `x1*`;
7. la función de predicción;
8. la flecha de predicción;
9. la comparación entre medición y predicción;
10. el error visual de traslación;
11. el error angular;
12. la normalización de ángulos;
13. el residuo matemático en $SE(2)$;
14. la covarianza;
15. la matriz de información;
16. las contribuciones individuales al coste;
17. cuatro estimaciones comparativas;
18. la corrección progresiva de `x1`;
19. el estado compatible;
20. la transición hacia un grafo con muchas mediciones.

Durante la fase principal, la medición verde permanece inmóvil.

La variable `x1` cambia desde:

```text
x1 inicial = (4.200 m, 3.000 m, 48.000°)
```

hasta:

```text
x1 final = (3.550 m, 2.630 m, 40.000°)
```

En cada fotograma se recalculan:

```text
z_hat01
e01
||Δp||
|Δθ|
E01
```

El coste ponderado disminuye desde:

```text
E01 = 20.932988
```

hasta un valor aproximadamente nulo.

La animación insiste en la diferencia conceptual:

```text
sensor → medición fija

variables + modelo → predicción variable

medición frente a predicción → residuo

residuo + información → coste
```

El vídeo termina mostrando que Pose Graph SLAM repite este mismo proceso para muchas aristas:

$$
F(x)
=
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

Cada medición produce su propia predicción y su propio residuo. La optimización posterior buscará el conjunto de variables que reduzca la suma de todos esos costes.

---

### 5.2.48. Resumen rápido

- Una variable representa una cantidad desconocida.
- El algoritmo mantiene una estimación de esa variable.
- El estado verdadero suele ser desconocido.
- Una medición es un dato producido por un sensor.
- Una medición contiene ruido e incertidumbre.
- La predicción se calcula aplicando un modelo a las variables actuales.
- Medición y predicción deben expresarse en espacios compatibles.
- En una pose relativa, la predicción es \(x_i^{-1}\oplus x_j\).
- Una medición relativa puede producir una pose global esperada.
- La pose esperada no es lo mismo que la medición.
- El residuo compara predicción y medición.
- El signo del residuo depende de la convención elegida.
- En \(SE(2)\) deben utilizarse composición e inversión.
- El error angular debe normalizarse.
- El residuo no es necesariamente el error verdadero del estado.
- Un residuo puede ser escalar o vectorial.
- Las componentes pueden tener unidades distintas.
- La covarianza representa incertidumbre.
- La matriz de información es la inversa de la covarianza.
- El coste ponderado es \(e^T\Omega e\).
- Varias mediciones producen varios residuos.
- El coste global suma sus contribuciones.
- Las mediciones ruidosas pueden ser incompatibles.
- La optimización busca un compromiso ponderado.
- Los jacobianos indican cómo cambia el residuo al cambiar las variables.

---

### 5.2.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce la arista como medición, incertidumbre y función de error |
| Función de coste | Utiliza los residuos individuales para construir un objetivo global |
| Mínimos cuadrados | Busca las variables que minimizan la suma de errores cuadrados |
| Mínimos cuadrados ponderados | Añade la matriz de información de cada medición |
| Gauss-Newton | Linealiza los residuos y calcula una corrección iterativa |
| Levenberg–Marquardt | Añade amortiguamiento para mejorar la estabilidad |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam) | Aplica variables de pose, mediciones relativas, predicciones y residuos a una trayectoria completa |
| Odometría | Produce mediciones relativas entre poses consecutivas |
| Cierres de ciclo | Añaden mediciones entre poses alejadas temporalmente |
| Fusión sensorial | Combina mediciones con incertidumbres diferentes |
| Calibración | Estima parámetros a partir de residuos entre observaciones y predicciones |

---

### 5.2.50. Siguiente lectura recomendada

Después de distinguir variables, mediciones, predicciones y residuos, el siguiente paso es estudiar cómo se combinan matemáticamente.

La continuidad natural es:

```text
variable
→ predicción
→ medición
→ residuo
→ coste individual
→ coste global
→ minimización
```

Lecturas recomendadas:

1. **Función de coste**  
   Para convertir cada residuo en una contribución escalar y sumar todas las restricciones.

2. **Mínimos cuadrados y mínimos cuadrados ponderados**  
   Para comprender por qué se minimizan residuos al cuadrado y cómo interviene la incertidumbre.

3. **Gauss-Newton y Levenberg–Marquardt**  
   Para calcular correcciones iterativas de las variables.

4. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-2-pose-graph-slam)  
   Para aplicar estas ideas a una trayectoria completa con odometría y cierres de ciclo.

> **Idea de continuidad:**  
> En este apartado se ha calculado el residuo de una medición. El siguiente paso consiste en reunir todos los residuos del grafo y encontrar las variables que minimizan su coste total.

---

---

## 🔝 Volver a los índices

- [Volver al índice de esta página](#indice-grafos-3)
- [Volver al índice maestro de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)

## ➡️ Continuaciones

- [Grafos-(4) — 5.3–5.7 · Coste, incertidumbre y optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(5) — 6–6.3 · Introducción a Graph SLAM, pose graph y loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(6) — 6.4–6.7 · Landmarks, asociación de datos y robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(7) — 6.8–8.10 · Multi-robot, herramientas, ejercicios y Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
