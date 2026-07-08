# Grafos

> Hoja explicativa de la subwiki **Métodos Matemáticos** dedicada a la teoría de grafos, sus algoritmos fundamentales y su aplicación en robótica, navegación, planificación, optimización y Graph SLAM.

> **Estado de la hoja:** 🟡 Borrador estructural  
> **Objetivo actual:** usar este documento como esqueleto base para ir completando apartado por apartado con teoría, ejemplos, código, imágenes, vídeos y enlaces reales al repositorio.

---

## 📌 Ficha rápida

| Campo | Información |
|---|---|
| Disciplina | Métodos Matemáticos |
| Hoja | Grafos |
| Nivel | Básico → Intermedio → Avanzado |
| Requisitos | Álgebra básica, programación básica en Python, matrices, geometría 2D básica |
| Herramientas previstas | Python, NetworkX, NumPy, Matplotlib, SciPy, ROS2, Gazebo, RViz, herramientas SLAM |
| Lenguaje principal | Python |
| Aplicaciones | Rutas, navegación, planificación, optimización, SLAM, percepción, multi-robot |
| Proyecto relacionado | TFG, ORB-SLAM3, ROS2, Gazebo, OpenCV, Robot Manipulador |
| Estado del código | TODO |
| Estado de imágenes | TODO |
| Estado de vídeos | TODO |

---

## 🧭 Antes de leer esta página

Te recomiendo haber leído o tener presentes estos conceptos:

- [[Métodos Matemáticos]]
- [[Matrices]]
- [[Transformaciones]]
- [[Optimización]]
- [[ROS2]]
- [[Gazebo]]
- [[OpenCV]]
- [[Robot Manipulador]]
- [[TFG]]
- [[ORB-SLAM3]]

Estos conceptos son útiles porque los grafos aparecerán tanto como estructuras matemáticas abstractas como en problemas reales de robótica: rutas, planificación, mapas, percepción, SLAM y optimización.

---

## 🧠 Mapa mental de la hoja

```mermaid
graph TD
    A[Grafos] --> B[Fundamentos]
    A --> C[Representación computacional]
    A --> D[Algoritmos]
    A --> E[Robótica]
    A --> F[Optimización]
    A --> G[Graph SLAM]
    A --> H[Proyecto final]

    B --> B1[Nodos]
    B --> B2[Aristas]
    B --> B3[Tipos de grafos]
    B --> B4[Caminos y ciclos]

    C --> C1[Lista de aristas]
    C --> C2[Lista de adyacencia]
    C --> C3[Matriz de adyacencia]

    D --> D1[BFS]
    D --> D2[DFS]
    D --> D3[Dijkstra]
    D --> D4[A*]
    D --> D5[Kruskal y Prim]
    D --> D6[Centralidad]

    E --> E1[Navegación]
    E --> E2[Planificación de movimiento]
    E --> E3[Planificación de tareas]
    E --> E4[Grafos semánticos]

    F --> F1[Restricciones]
    F --> F2[Errores]
    F --> F3[Costes]
    F --> F4[Incertidumbre]
    F --> F5[Priors]

    G --> G1[Pose Graph SLAM]
    G --> G2[Loop closure]
    G --> G3[Landmarks]
    G --> G4[Asociación de datos]
    G --> G5[Funciones robustas]
    G --> G6[Multi-robot SLAM]

    A --> I[ROS2]
    A --> J[Gazebo]
    A --> K[OpenCV]
    A --> L[TFG]
    A --> M[Robot Manipulador]
```

---

## 📑 Índice

1. [Fundamentos de grafos](#1-fundamentos-de-grafos)
   - [1.1. Qué es un grafo y por qué es útil](#11-qué-es-un-grafo-y-por-qué-es-útil)
   - [1.2. Elementos básicos de un grafo](#12-elementos-básicos-de-un-grafo)
   - [1.3. Tipos de grafos](#13-tipos-de-grafos)
   - [1.4. Caminos, ciclos, conectividad y árboles](#14-caminos-ciclos-conectividad-y-árboles)
2. [Representación computacional de grafos](#2-representación-computacional-de-grafos)
   - [2.1. Cómo representar un grafo en un ordenador](#21-cómo-representar-un-grafo-en-un-ordenador)
3. [Algoritmos fundamentales en grafos](#3-algoritmos-fundamentales-en-grafos)
   - [3.1. Búsqueda en anchura: BFS](#31-búsqueda-en-anchura-bfs)
   - [3.2. Búsqueda en profundidad: DFS](#32-búsqueda-en-profundidad-dfs)
   - [3.3. Caminos mínimos con Dijkstra](#33-caminos-mínimos-con-dijkstra)
   - [3.4. Caminos mínimos con A*](#34-caminos-mínimos-con-a)
   - [3.5. Otros algoritmos de caminos mínimos](#35-otros-algoritmos-de-caminos-mínimos)
   - [3.6. Árboles de expansión mínima: Prim y Kruskal](#36-árboles-de-expansión-mínima-prim-y-kruskal)
   - [3.7. Union-Find y componentes conectadas](#37-union-find-y-componentes-conectadas)
   - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)
   - [3.9. Flujo máximo y cortes mínimos](#39-flujo-máximo-y-cortes-mínimos)
   - [3.10. Centralidad, PageRank y comunidades](#310-centralidad-pagerank-y-comunidades)
4. [Grafos aplicados a robótica](#4-grafos-aplicados-a-robótica)
   - [4.1. Por qué los grafos son importantes en robótica](#41-por-qué-los-grafos-son-importantes-en-robótica)
   - [4.2. Grafos para navegación](#42-grafos-para-navegación)
   - [4.3. Grafos para planificación de movimiento](#43-grafos-para-planificación-de-movimiento)
   - [4.4. Grafos para planificación de tareas](#44-grafos-para-planificación-de-tareas)
   - [4.5. Grafos de conocimiento y grafos semánticos](#45-grafos-de-conocimiento-y-grafos-semánticos)
5. [Matemáticas para optimización en grafos](#5-matemáticas-para-optimización-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#51-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#52-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#53-funciones-de-coste-y-mínimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#54-incertidumbre-covarianza-y-matriz-de-información)
   - [5.5. Priors y anclaje del grafo](#55-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#56-optimización-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#57-jacobianos-y-estructura-dispersa)
6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#61-introducción-a-slam)
   - [6.2. Pose Graph SLAM](#62-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](#63-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#64-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#65-error-de-observación-pose-landmark)
   - [6.6. Asociación de datos](#66-asociación-de-datos)
   - [6.7. Funciones robustas](#67-funciones-robustas)
   - [6.8. SLAM multi-robot](#68-slam-multi-robot)
7. [Herramientas, ejercicios y proyecto final](#7-herramientas-ejercicios-y-proyecto-final)
   - [7.1. Librerías y herramientas de optimización de grafos](#71-librerías-y-herramientas-de-optimización-de-grafos)
   - [7.2. Ejemplos visuales y ejercicios básicos](#72-ejemplos-visuales-y-ejercicios-básicos)
   - [7.3. Proyecto final: Graph SLAM 2D guiado](#73-proyecto-final-graph-slam-2d-guiado)
8. [Resumen, códigos y conexiones](#8-resumen-códigos-y-conexiones)
   - [8.1. Ideas principales](#81-ideas-principales)
   - [8.2. Tabla de códigos y demos](#82-tabla-de-códigos-y-demos)
   - [8.3. Posibles relaciones con otras disciplinas](#83-posibles-relaciones-con-otras-disciplinas)
   - [8.4. Conexiones con otras páginas](#84-conexiones-con-otras-páginas)
   - [8.5. Siguiente lectura recomendada](#85-siguiente-lectura-recomendada)

---

# 1. Fundamentos de grafos

## 1.1. Qué es un grafo y por qué es útil

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar qué es un grafo desde cero, entendiendo los nodos como entidades y las aristas como relaciones. Introducir la idea de que los grafos permiten convertir relaciones en problemas matemáticos analizables.

- **Código previsto:**  
  `01_crear_grafo_basico.py`

- **Descripción breve del código:**  
  TODO: crear un grafo sencillo de habitaciones de una casa, donde los nodos sean lugares y las aristas sean conexiones físicas entre ellos.

- **GUI / resultado visual:**  
  TODO: ventana con una figura del grafo dibujado, con nodos etiquetados y aristas simples.

- **Vídeo:**  
  TODO: vídeo corto de ejecución del script mostrando el grafo generado.

- **Imágenes:**  
  TODO: imagen final del grafo básico.

- **Posibles relaciones con otras disciplinas:**  
  Robótica móvil, navegación, mapas topológicos, Graph SLAM, ROS2, Gazebo.

---

## 1.2. Elementos básicos de un grafo

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar nodo, arista, vecino, grado, camino, ciclo, componente conexa y adyacencia.

- **Código previsto:**  
  `02_elementos_basicos_grafo.py`

- **Descripción breve del código:**  
  TODO: crear un grafo y resaltar un nodo concreto, sus vecinos y sus aristas incidentes.

- **GUI / resultado visual:**  
  TODO: figura con un nodo destacado, sus vecinos resaltados y una anotación con su grado.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen con nodo, vecinos y grado.

- **Posibles relaciones con otras disciplinas:**  
  Programación, estructuras de datos, BFS, DFS, conectividad, análisis de redes.

---

## 1.3. Tipos de grafos

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar grafos dirigidos, no dirigidos, ponderados, no ponderados, conexos, no conexos, cíclicos y acíclicos.

- **Código previsto:**  
  `03_tipos_de_grafos.py`

- **Descripción breve del código:**  
  TODO: generar una figura comparativa con varios tipos de grafos.

- **GUI / resultado visual:**  
  TODO: ventana con varios subgráficos: grafo no dirigido, dirigido, ponderado, cíclico, acíclico y no conexo.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen comparativa de tipos de grafos.

- **Posibles relaciones con otras disciplinas:**  
  Planificación, control de tareas, dependencias, navegación, SLAM, redes.

---

## 1.4. Caminos, ciclos, conectividad y árboles

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar caminos, ciclos, conectividad, componentes conexas, árboles y bosques.

- **Código previsto:**  
  `04_caminos_ciclos_arboles.py`

- **Descripción breve del código:**  
  TODO: crear tres grafos: uno con un camino resaltado, otro con un ciclo resaltado y otro que sea un árbol.

- **GUI / resultado visual:**  
  TODO: figura con tres paneles: camino, ciclo y árbol.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen comparativa.

- **Posibles relaciones con otras disciplinas:**  
  DFS, detección de ciclos, árboles de expansión mínima, SLAM, planificación.

---

# 2. Representación computacional de grafos

## 2.1. Cómo representar un grafo en un ordenador

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar lista de aristas, lista de adyacencia, matriz de adyacencia, matriz ponderada y matriz de incidencia.

- **Código previsto:**  
  `05_representaciones_grafo.py`

- **Descripción breve del código:**  
  TODO: crear un grafo pequeño y mostrar al mismo tiempo su dibujo, su lista de aristas, su lista de adyacencia y su matriz de adyacencia.

- **GUI / resultado visual:**  
  TODO: figura dividida en zonas: grafo, lista de aristas, lista de adyacencia y matriz.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del grafo junto con sus representaciones internas.

- **Posibles relaciones con otras disciplinas:**  
  Programación, Python, NetworkX, matrices, algoritmos, ROS2, planificación.

---

# 3. Algoritmos fundamentales en grafos

## 3.1. Búsqueda en anchura: BFS

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar BFS como algoritmo que explora el grafo por niveles.

- **Código previsto:**  
  `06_bfs_animado.py`

- **Descripción breve del código:**  
  TODO: ejecutar BFS sobre un grafo pequeño y generar una animación paso a paso.

- **GUI / resultado visual:**  
  TODO: ventana animada donde se colorean los nodos en el orden de visita y se muestra la cola actual.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen final con el orden de visita.

- **Posibles relaciones con otras disciplinas:**  
  Navegación en mapas sin pesos, exploración, robots móviles, planificación básica.

---

## 3.2. Búsqueda en profundidad: DFS

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar DFS como algoritmo que avanza por un camino hasta el fondo antes de retroceder.

- **Código previsto:**  
  `07_dfs_animado.py`

- **Descripción breve del código:**  
  TODO: ejecutar DFS sobre el mismo grafo de BFS para comparar ambos recorridos.

- **GUI / resultado visual:**  
  TODO: animación con camino actual, nodos visitados y retrocesos.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen final del recorrido DFS.

- **Posibles relaciones con otras disciplinas:**  
  Detección de ciclos, backtracking, planificación de acciones, búsqueda en espacios de estados.

---

## 3.3. Caminos mínimos con Dijkstra

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo Dijkstra encuentra caminos mínimos en grafos con pesos no negativos.

- **Código previsto:**  
  `08_dijkstra_visual.py`

- **Descripción breve del código:**  
  TODO: crear un grafo ponderado y calcular el camino mínimo desde un origen hasta un destino.

- **GUI / resultado visual:**  
  TODO: figura con grafo ponderado, pesos, camino mínimo resaltado y tabla de distancias.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del camino mínimo.

- **Posibles relaciones con otras disciplinas:**  
  Navegación robótica, mapas, rutas, logística, planificación con costes.

---

## 3.4. Caminos mínimos con A*

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar A* como búsqueda guiada por heurística.

- **Código previsto:**  
  `09_astar_grid.py`

- **Descripción breve del código:**  
  TODO: crear un mapa de cuadrícula con obstáculos, inicio y objetivo; aplicar A* para encontrar una ruta.

- **GUI / resultado visual:**  
  TODO: imagen tipo grid con inicio, objetivo, obstáculos, celdas exploradas y camino final.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del grid con la ruta encontrada.

- **Interacción:**  
  No necesaria en la primera versión. Opcional en el futuro: permitir colocar obstáculos.

- **Posibles relaciones con otras disciplinas:**  
  ROS2 Nav2, Gazebo, navegación autónoma, robots móviles, planificación de rutas.

---

## 3.5. Otros algoritmos de caminos mínimos

- **Descripción breve de lo que se va a hacer:**  
  TODO: presentar Bellman-Ford y Floyd-Warshall como alternativas a Dijkstra y A*.

- **Código previsto:**  
  `10_bellman_ford_visual.py`

- **Código adicional previsto:**  
  `10_floyd_warshall_matriz.py`

- **Descripción breve del código:**  
  TODO: Bellman-Ford sobre grafo dirigido con pesos negativos; Floyd-Warshall mostrando matriz inicial y matriz final de distancias.

- **GUI / resultado visual:**  
  TODO: grafo dirigido con distancias finales y matrices de caminos mínimos.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen del grafo y de las matrices.

- **Posibles relaciones con otras disciplinas:**  
  Optimización, planificación global, análisis de redes, teoría de costes.

---

## 3.6. Árboles de expansión mínima: Prim y Kruskal

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo conectar todos los nodos con coste mínimo y sin ciclos.

- **Código previsto:**  
  `11_arbol_expansion_minima.py`

- **Descripción breve del código:**  
  TODO: crear un grafo ponderado y calcular su árbol de expansión mínima.

- **GUI / resultado visual:**  
  TODO: dos paneles: grafo original y árbol de expansión mínima.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen comparativa.

- **Posibles relaciones con otras disciplinas:**  
  Diseño de redes, sensores distribuidos, mapas, telecomunicaciones, optimización.

---

## 3.7. Union-Find y componentes conectadas

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar Union-Find como estructura para unir conjuntos y detectar componentes conectadas.

- **Código previsto:**  
  `12_union_find_componentes.py`

- **Descripción breve del código:**  
  TODO: crear un grafo con varias componentes y colorearlas por grupo.

- **GUI / resultado visual:**  
  TODO: figura donde cada componente conexa aparece diferenciada y se muestra una lista de componentes.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen de componentes conectadas.

- **Posibles relaciones con otras disciplinas:**  
  Kruskal, segmentación de mapas, fusión de grafos, multi-robot SLAM.

---

## 3.8. Grafos dirigidos acíclicos y ordenamiento topológico

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar DAGs y ordenamiento topológico para dependencias.

- **Código previsto:**  
  `13_orden_topologico.py`

- **Descripción breve del código:**  
  TODO: crear un grafo de tareas robóticas y calcular un orden válido.

- **GUI / resultado visual:**  
  TODO: grafo dirigido de dependencias y lista ordenada de tareas.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen del grafo de tareas.

- **Posibles relaciones con otras disciplinas:**  
  ROS2 Actions, automatización, planificación simbólica, robots industriales, N8N.

---

## 3.9. Flujo máximo y cortes mínimos

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar flujo máximo y corte mínimo como problemas de capacidad en redes.

- **Código previsto:**  
  `14_flujo_maximo.py`

- **Descripción breve del código:**  
  TODO: crear una red con fuente, sumidero y capacidades.

- **GUI / resultado visual:**  
  TODO: figura con aristas etiquetadas como flujo/capacidad y valor de flujo máximo.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen de la red con flujo máximo.

- **Posibles relaciones con otras disciplinas:**  
  Logística, redes de comunicación, tráfico, almacenes, coordinación multi-robot.

---

## 3.10. Centralidad, PageRank y comunidades

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar métricas de importancia de nodos y detección de comunidades.

- **Código previsto:**  
  `15_centralidad_comunidades.py`

- **Descripción breve del código:**  
  TODO: crear una red y calcular centralidad de grado, PageRank y comunidades.

- **GUI / resultado visual:**  
  TODO: figura con paneles para centralidad, PageRank y comunidades.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen comparativa.

- **Posibles relaciones con otras disciplinas:**  
  Mapas topológicos, análisis de redes, grafos semánticos, planificación de espacios.

---

# 4. Grafos aplicados a robótica

## 4.1. Por qué los grafos son importantes en robótica

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar usos generales de grafos en robótica: navegación, planificación, SLAM, tareas, conocimiento y multi-robot.

- **Código previsto:**  
  `16_grafos_en_robotica_resumen.py`

- **Descripción breve del código:**  
  TODO: generar una figura resumen con varios mini grafos representando distintos problemas robóticos.

- **GUI / resultado visual:**  
  TODO: mapa conceptual visual con navegación, manipulación, SLAM, tareas y conocimiento semántico.

- **Vídeo:**  
  TODO: no necesario.

- **Imágenes:**  
  TODO: imagen resumen.

- **Posibles relaciones con otras disciplinas:**  
  ROS2, Gazebo, OpenCV, Robot Manipulador, TFG, Control, Métodos Matemáticos.

---

## 4.2. Grafos para navegación

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar mapas topológicos y rutas en robots móviles.

- **Código previsto:**  
  `17_navegacion_topologica.py`

- **Descripción breve del código:**  
  TODO: crear un mapa topológico de una casa o almacén y calcular una ruta.

- **GUI / resultado visual:**  
  TODO: grafo de habitaciones o zonas con ruta resaltada.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del mapa topológico.

- **Posibles relaciones con otras disciplinas:**  
  ROS2, Gazebo, Nav2, robots móviles, Dijkstra, A*.

---

## 4.3. Grafos para planificación de movimiento

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo representar configuraciones de robot como nodos y movimientos válidos como aristas.

- **Código previsto:**  
  `18_prm_robot_movil.py`

- **Código adicional opcional:**  
  `18_brazo_2d_configuraciones.py`

- **Descripción breve del código:**  
  TODO: crear un roadmap probabilístico en 2D con obstáculos; opcionalmente mostrar configuraciones de un brazo planar.

- **GUI / resultado visual:**  
  TODO: espacio con obstáculos, nodos muestreados, aristas válidas y camino final.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del roadmap y camino.

- **Posibles relaciones con otras disciplinas:**  
  Robot Manipulador, cinemática, planificación de trayectorias, Gazebo, control.

---

## 4.4. Grafos para planificación de tareas

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar acciones, dependencias y secuencias de misión mediante grafos dirigidos.

- **Código previsto:**  
  `19_planificacion_tareas_robot.py`

- **Descripción breve del código:**  
  TODO: crear un grafo de acciones para una misión robótica.

- **GUI / resultado visual:**  
  TODO: grafo dirigido de acciones y lista de ejecución.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen del grafo de tareas.

- **Posibles relaciones con otras disciplinas:**  
  ROS2 Actions, N8N, automatización, robots manipuladores, planificación simbólica.

---

## 4.5. Grafos de conocimiento y grafos semánticos

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo representar objetos, lugares y relaciones semánticas mediante grafos.

- **Código previsto:**  
  `20_grafo_conocimiento_robot.py`

- **Descripción breve del código:**  
  TODO: crear un grafo semántico con objetos, lugares y relaciones.

- **GUI / resultado visual:**  
  TODO: grafo con nodos como `taza`, `mesa`, `cocina`, `robot`, `persona` y aristas etiquetadas.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen del grafo semántico.

- **Posibles relaciones con otras disciplinas:**  
  OpenCV, percepción, IA, planificación de tareas, robots domésticos, grafos de conocimiento.

---

# 5. Matemáticas para optimización en grafos

## 5.1. De grafos normales a grafos de restricciones

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar que en Graph SLAM una arista no solo conecta, sino que impone una restricción entre variables.

- **Código previsto:**  
  `21_grafo_restricciones_basico.py`

- **Descripción breve del código:**  
  TODO: crear dos poses conectadas por una medición relativa y visualizar el error.

- **GUI / resultado visual:**  
  TODO: figura con poses, flecha de medición esperada, flecha de relación actual y error.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen del grafo de restricciones.

- **Posibles relaciones con otras disciplinas:**  
  Graph SLAM, odometría, sensores, optimización, control, estimación.

---

## 5.2. Variables, mediciones, predicciones y errores

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar variable estimada, medición, predicción y error.

- **Código previsto:**  
  `22_medicion_prediccion_error.py`

- **Descripción breve del código:**  
  TODO: crear un ejemplo 2D con dos poses y una medición relativa.

- **GUI / resultado visual:**  
  TODO: figura mostrando medición, predicción y error.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen con flechas de medición, predicción y error.

- **Posibles relaciones con otras disciplinas:**  
  Mínimos cuadrados, filtros, estimación, sensores, SLAM, visión.

---

## 5.3. Funciones de coste y mínimos cuadrados

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar que optimizar consiste en minimizar una función de coste construida a partir de errores.

- **Código previsto:**  
  `23_funcion_coste_minimos_cuadrados.py`

- **Descripción breve del código:**  
  TODO: dibujar una función de coste sencilla y marcar el mínimo.

- **GUI / resultado visual:**  
  TODO: gráfica coste-variable con mínimo resaltado.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: gráfica de la función de coste.

- **Posibles relaciones con otras disciplinas:**  
  Optimización, control, calibración, ajuste de modelos, Graph SLAM.

---

## 5.4. Incertidumbre, covarianza y matriz de información

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar incertidumbre, covarianza, matriz de información y peso de mediciones.

- **Código previsto:**  
  `24_incertidumbre_pesos.py`

- **Descripción breve del código:**  
  TODO: mostrar dos mediciones con distinta incertidumbre y peso.

- **GUI / resultado visual:**  
  TODO: puntos medidos con círculos o elipses de incertidumbre y pesos asociados.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen de medición fiable y medición poco fiable.

- **Posibles relaciones con otras disciplinas:**  
  Sensores, LiDAR, cámara, IMU, odometría, filtros probabilísticos, SLAM.

---

## 5.5. Priors y anclaje del grafo

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar por qué un grafo relativo necesita un prior para anclarse al mundo.

- **Código previsto:**  
  `25_prior_anclaje_grafo.py`

- **Descripción breve del código:**  
  TODO: comparar un pequeño grafo de poses sin prior y con prior.

- **GUI / resultado visual:**  
  TODO: dos paneles: grafo sin prior y grafo con primera pose anclada.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen comparativa.

- **Posibles relaciones con otras disciplinas:**  
  SLAM, landmarks conocidos, GPS, sistemas de referencia, transformaciones.

---

## 5.6. Optimización no lineal

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar de forma intuitiva que muchos problemas de SLAM son no lineales y se resuelven iterativamente.

- **Código previsto:**  
  `26_optimizacion_iterativa.py`

- **Descripción breve del código:**  
  TODO: ajustar una curva a puntos con ruido y mostrar cómo baja el coste por iteración.

- **GUI / resultado visual:**  
  TODO: puntos con ruido, curva inicial, curva final y coste por iteración.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen inicial/final y gráfica de coste.

- **Posibles relaciones con otras disciplinas:**  
  Gauss-Newton, Levenberg-Marquardt, calibración, visión, control, SLAM.

---

## 5.7. Jacobianos y estructura dispersa

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar que cada restricción afecta solo a algunas variables y que por eso las matrices de SLAM son dispersas.

- **Código previsto:**  
  `27_matriz_dispersa_slam.py`

- **Descripción breve del código:**  
  TODO: crear un pose graph pequeño y mostrar la estructura de matriz dispersa asociada.

- **GUI / resultado visual:**  
  TODO: grafo de poses a la izquierda y matriz dispersa a la derecha.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen del grafo y matriz dispersa.

- **Posibles relaciones con otras disciplinas:**  
  Optimización a gran escala, álgebra lineal, GTSAM, g2o, Ceres, SLAM.

---

# 6. Graph SLAM y SLAM basado en grafos

## 6.1. Introducción a SLAM

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar localización y mapeado simultáneos, deriva y necesidad de corrección global.

- **Código previsto:**  
  `28_slam_deriva_odometria.py`

- **Descripción breve del código:**  
  TODO: simular una trayectoria real y una trayectoria estimada con odometría ruidosa.

- **GUI / resultado visual:**  
  TODO: figura comparando trayectoria real, trayectoria estimada y error acumulado.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen de trayectoria real frente a odometría con deriva.

- **Posibles relaciones con otras disciplinas:**  
  TFG, ORB-SLAM3, OpenCV, ROS2, Gazebo, visión, sensores.

---

## 6.2. Pose Graph SLAM

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar que los vértices son poses y las aristas son mediciones relativas.

- **Código previsto:**  
  `29_pose_graph_slam_basico.py`

- **Descripción breve del código:**  
  TODO: crear un pose graph 2D con poses, odometría, prior y optimización sencilla.

- **GUI / resultado visual:**  
  TODO: dos paneles: trayectoria antes y después de optimizar.

- **Vídeo:**  
  TODO: principal.

- **Imágenes:**  
  TODO: imagen antes/después.

- **Posibles relaciones con otras disciplinas:**  
  Optimización, odometría, ROS2, ORB-SLAM3, Cartographer, RTAB-Map.

---

## 6.3. Loop closure o cierre de bucle

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo reconocer un lugar ya visitado añade una restricción que corrige deriva.

- **Código previsto:**  
  `30_loop_closure.py`

- **Descripción breve del código:**  
  TODO: simular una trayectoria cuadrada o circular que no cierra bien, añadir loop closure y optimizar.

- **GUI / resultado visual:**  
  TODO: trayectoria con deriva, arista de loop closure y trayectoria corregida.

- **Vídeo:**  
  TODO: imprescindible.

- **Imágenes:**  
  TODO: imagen antes/después del loop closure.

- **Posibles relaciones con otras disciplinas:**  
  ORB-SLAM3, reconocimiento de lugares, OpenCV, matching, funciones robustas.

---

## 6.4. Landmarks en SLAM

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar landmarks conocidos y desconocidos dentro de un grafo SLAM.

- **Código previsto:**  
  `31_landmarks_slam.py`

- **Descripción breve del código:**  
  TODO: crear una trayectoria de robot con observaciones hacia varios landmarks.

- **GUI / resultado visual:**  
  TODO: poses del robot, landmarks y líneas de observación.

- **Vídeo:**  
  TODO: opcional/recomendable.

- **Imágenes:**  
  TODO: imagen de poses observando landmarks.

- **Posibles relaciones con otras disciplinas:**  
  OpenCV, AprilTags, detección de características, balizas, mapas semánticos.

---

## 6.5. Error de observación pose-landmark

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo comparar una observación medida con una observación predicha.

- **Código previsto:**  
  `32_error_pose_landmark.py`

- **Descripción breve del código:**  
  TODO: crear una pose, un landmark y representar distancia/ángulo medidos frente a predichos.

- **GUI / resultado visual:**  
  TODO: robot como flecha, landmark, distancia, ángulo y errores.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: imagen geométrica del error pose-landmark.

- **Posibles relaciones con otras disciplinas:**  
  Geometría, visión, calibración, sensores, optimización, SLAM.

---

## 6.6. Asociación de datos

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo decidir si una observación corresponde a un landmark o lugar ya visto.

- **Código previsto:**  
  `33_asociacion_datos.py`

- **Descripción breve del código:**  
  TODO: simular landmarks conocidos y nuevas observaciones con ruido.

- **GUI / resultado visual:**  
  TODO: asociaciones correctas, dudosas y falsas.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen de asociaciones entre observaciones y landmarks.

- **Posibles relaciones con otras disciplinas:**  
  OpenCV, matching, ICP, scan matching, ORB-SLAM3, loop closure.

---

## 6.7. Funciones robustas

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar por qué una medición falsa puede deformar el mapa y cómo las funciones robustas reducen su efecto.

- **Código previsto:**  
  `34_funciones_robustas.py`

- **Descripción breve del código:**  
  TODO: comparar optimización normal con optimización robusta ante una arista falsa.

- **GUI / resultado visual:**  
  TODO: dos paneles: sin función robusta y con función robusta; gráfica de penalización.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen comparativa y gráfica de coste robusto.

- **Posibles relaciones con otras disciplinas:**  
  Asociación de datos, loop closures falsos, SLAM real, estadística robusta.

---

## 6.8. SLAM multi-robot

- **Descripción breve de lo que se va a hacer:**  
  TODO: explicar cómo varios robots pueden fusionar grafos mediante restricciones entre poses de robots distintos.

- **Código previsto:**  
  `35_multi_robot_slam.py`

- **Descripción breve del código:**  
  TODO: simular dos trayectorias independientes y alinearlas mediante inter-robot loop closures.

- **GUI / resultado visual:**  
  TODO: mapas separados, detección de lugares comunes y mapas alineados.

- **Vídeo:**  
  TODO: recomendable.

- **Imágenes:**  
  TODO: imagen antes/después de la fusión.

- **Posibles relaciones con otras disciplinas:**  
  ROS2 multi-robot, comunicación, fusión de mapas, coordinación, transformaciones.

---

# 7. Herramientas, ejercicios y proyecto final

## 7.1. Librerías y herramientas de optimización de grafos

- **Descripción breve de lo que se va a hacer:**  
  TODO: presentar herramientas reales como g2o, GTSAM, Ceres, SciPy, ORB-SLAM3, Cartographer y RTAB-Map.

- **Código previsto:**  
  No obligatorio en la primera versión.

- **Descripción breve del código:**  
  TODO: si se añade más adelante, crear ejemplos mínimos con SciPy o GTSAM.

- **GUI / resultado visual:**  
  TODO: pipeline visual `Sensores → Grafo → Factores → Optimizador → Trayectoria corregida`.

- **Vídeo:**  
  TODO: no necesario en la primera versión.

- **Imágenes:**  
  TODO: imagen/pipeline de herramientas.

- **Posibles relaciones con otras disciplinas:**  
  TFG, ORB-SLAM3, ROS2, OpenCV, Gazebo, optimización.

---

## 7.2. Ejemplos visuales y ejercicios básicos

- **Descripción breve de lo que se va a hacer:**  
  TODO: crear ejercicios de repaso visual para consolidar conceptos.

- **Código previsto:**  
  `37_laboratorio_ejercicios_grafos.py`

- **Descripción breve del código:**  
  TODO: generar varias imágenes de ejercicios resueltos.

- **GUI / resultado visual:**  
  TODO: figuras de grados, BFS, DFS, Dijkstra, ciclos y pose graph.

- **Vídeo:**  
  TODO: opcional.

- **Imágenes:**  
  TODO: colección de imágenes de ejercicios.

- **Posibles relaciones con otras disciplinas:**  
  Docencia, repaso, ejercicios de programación, robótica básica.

---

## 7.3. Proyecto final: Graph SLAM 2D guiado

- **Descripción breve de lo que se va a hacer:**  
  TODO: cerrar la hoja con un proyecto que conecte grafos, restricciones, errores, pesos, prior, loop closure y optimización.

- **Código previsto:**  
  `38_proyecto_final_graph_slam_2d.py`

- **Descripción breve del código:**  
  TODO: crear trayectoria real, simular odometría con ruido, construir pose graph, añadir prior, añadir loop closure, optimizar y comparar resultados.

- **GUI / resultado visual:**  
  TODO: figura con trayectoria real, odometría con deriva, grafo de restricciones, trayectoria optimizada y coste por iteración.

- **Vídeo:**  
  TODO: vídeo principal de cierre.

- **Imágenes:**  
  TODO: imagen final comparativa.

- **Posibles relaciones con otras disciplinas:**  
  TFG, ORB-SLAM3, ROS2, Gazebo, OpenCV, optimización, robótica móvil.

---

# 8. Resumen, códigos y conexiones

## 8.1. Ideas principales

- **Descripción breve de lo que se va a hacer:**  
  TODO: resumir los conceptos esenciales de la hoja.

- **Contenido previsto:**  
  - Un grafo representa entidades y relaciones.
  - Los algoritmos permiten recorrer, buscar, optimizar y analizar grafos.
  - En robótica los grafos aparecen en navegación, planificación, percepción y SLAM.
  - Graph SLAM usa grafos de restricciones.
  - Las aristas pueden tener pesos relacionados con incertidumbre.
  - Los loop closures corrigen deriva.
  - Las funciones robustas ayudan contra mediciones falsas.

- **Código previsto:**  
  No.

- **GUI / resultado visual:**  
  TODO: opcional, mapa mental resumen.

- **Vídeo:**  
  No.

- **Imágenes:**  
  TODO: opcional.

---

## 8.2. Tabla de códigos y demos

- **Descripción breve de lo que se va a hacer:**  
  TODO: listar todos los scripts, su apartado, qué muestran, enlace al código, imagen y vídeo.

| Apartado | Código | Qué muestra | Imagen | Vídeo | Estado |
|---|---|---|---|---|---|
| 1.1 | `01_crear_grafo_basico.py` | Grafo básico de habitaciones | TODO | TODO | 🔴 Pendiente |
| 1.2 | `02_elementos_basicos_grafo.py` | Nodo, vecinos y grado | TODO | TODO | 🔴 Pendiente |
| 1.3 | `03_tipos_de_grafos.py` | Tipos de grafos | TODO | TODO | 🔴 Pendiente |
| 1.4 | `04_caminos_ciclos_arboles.py` | Caminos, ciclos y árboles | TODO | TODO | 🔴 Pendiente |
| 2.1 | `05_representaciones_grafo.py` | Representaciones computacionales | TODO | TODO | 🔴 Pendiente |
| 3.1 | `06_bfs_animado.py` | BFS animado | TODO | TODO | 🔴 Pendiente |
| 3.2 | `07_dfs_animado.py` | DFS animado | TODO | TODO | 🔴 Pendiente |
| 3.3 | `08_dijkstra_visual.py` | Dijkstra | TODO | TODO | 🔴 Pendiente |
| 3.4 | `09_astar_grid.py` | A* en cuadrícula | TODO | TODO | 🔴 Pendiente |
| 3.5 | `10_bellman_ford_visual.py` | Bellman-Ford | TODO | TODO | 🔴 Pendiente |
| 3.5 | `10_floyd_warshall_matriz.py` | Floyd-Warshall | TODO | TODO | 🔴 Pendiente |
| 3.6 | `11_arbol_expansion_minima.py` | Prim/Kruskal | TODO | TODO | 🔴 Pendiente |
| 3.7 | `12_union_find_componentes.py` | Componentes conectadas | TODO | TODO | 🔴 Pendiente |
| 3.8 | `13_orden_topologico.py` | DAG y orden topológico | TODO | TODO | 🔴 Pendiente |
| 3.9 | `14_flujo_maximo.py` | Flujo máximo | TODO | TODO | 🔴 Pendiente |
| 3.10 | `15_centralidad_comunidades.py` | Centralidad y comunidades | TODO | TODO | 🔴 Pendiente |
| 4.1 | `16_grafos_en_robotica_resumen.py` | Resumen de grafos en robótica | TODO | TODO | 🔴 Pendiente |
| 4.2 | `17_navegacion_topologica.py` | Navegación topológica | TODO | TODO | 🔴 Pendiente |
| 4.3 | `18_prm_robot_movil.py` | PRM / planificación de movimiento | TODO | TODO | 🔴 Pendiente |
| 4.3 | `18_brazo_2d_configuraciones.py` | Brazo planar 2D | TODO | TODO | 🔴 Pendiente |
| 4.4 | `19_planificacion_tareas_robot.py` | Planificación de tareas | TODO | TODO | 🔴 Pendiente |
| 4.5 | `20_grafo_conocimiento_robot.py` | Grafo semántico | TODO | TODO | 🔴 Pendiente |
| 5.1 | `21_grafo_restricciones_basico.py` | Grafo de restricciones | TODO | TODO | 🔴 Pendiente |
| 5.2 | `22_medicion_prediccion_error.py` | Medición, predicción y error | TODO | TODO | 🔴 Pendiente |
| 5.3 | `23_funcion_coste_minimos_cuadrados.py` | Función de coste | TODO | TODO | 🔴 Pendiente |
| 5.4 | `24_incertidumbre_pesos.py` | Incertidumbre y pesos | TODO | TODO | 🔴 Pendiente |
| 5.5 | `25_prior_anclaje_grafo.py` | Prior y anclaje | TODO | TODO | 🔴 Pendiente |
| 5.6 | `26_optimizacion_iterativa.py` | Optimización iterativa | TODO | TODO | 🔴 Pendiente |
| 5.7 | `27_matriz_dispersa_slam.py` | Matriz dispersa | TODO | TODO | 🔴 Pendiente |
| 6.1 | `28_slam_deriva_odometria.py` | Deriva en SLAM | TODO | TODO | 🔴 Pendiente |
| 6.2 | `29_pose_graph_slam_basico.py` | Pose Graph SLAM básico | TODO | TODO | 🔴 Pendiente |
| 6.3 | `30_loop_closure.py` | Loop closure | TODO | TODO | 🔴 Pendiente |
| 6.4 | `31_landmarks_slam.py` | Landmarks | TODO | TODO | 🔴 Pendiente |
| 6.5 | `32_error_pose_landmark.py` | Error pose-landmark | TODO | TODO | 🔴 Pendiente |
| 6.6 | `33_asociacion_datos.py` | Asociación de datos | TODO | TODO | 🔴 Pendiente |
| 6.7 | `34_funciones_robustas.py` | Funciones robustas | TODO | TODO | 🔴 Pendiente |
| 6.8 | `35_multi_robot_slam.py` | SLAM multi-robot | TODO | TODO | 🔴 Pendiente |
| 7.2 | `37_laboratorio_ejercicios_grafos.py` | Ejercicios visuales | TODO | TODO | 🔴 Pendiente |
| 7.3 | `38_proyecto_final_graph_slam_2d.py` | Proyecto final Graph SLAM 2D | TODO | TODO | 🔴 Pendiente |

---

## 8.3. Posibles relaciones con otras disciplinas

- **Descripción breve de lo que se va a hacer:**  
  TODO: usar esta sección como zona de planificación de enlaces futuros hacia otras hojas y subwikis.

| Disciplina / Subwiki | Relación con Grafos | Páginas futuras o existentes a enlazar |
|---|---|---|
| [[Métodos Matemáticos]] | Base matemática general de grafos, matrices, optimización y álgebra | [[Matrices]], [[Transformaciones]], [[Optimización]] |
| [[ROS2]] | Comunicación, navegación, planificación, acciones, grafos de nodos | [[Nodos]], [[Publisher Subscriber]], [[Acciones]], [[Archivo Launch]] |
| [[Gazebo]] | Simulación de robots, sensores, mapas y mundos donde aplicar planificación | [[URDF]], [[Actuadores y Sensores]], [[PX4 SITL]] |
| [[OpenCV]] | SLAM visual, detección de características, matching, reconstrucción 3D | [[Calibración de la Cámara]], [[Reconstrucción 3D]], [[Keypoints]], [[Matching]] |
| [[TFG]] | Aplicación integradora: dron, simulación, ROS2, Gazebo, visión y SLAM | [[Explicación]], [[ORB-SLAM3]] |
| [[Robot Manipulador]] | Planificación de movimiento, cinemática, configuraciones y trayectorias | [[Modelo Cinemático Directo]], [[Modelo Cinemático Inverso]], [[Transformaciones]] |
| [[Master]] | Control, sistemas mecatrónicos, sensores, tiempo real y optimización | [[Modelado y Control de Sistemas Mecatrónicos y Robots]], [[Sistemas de Control Inteligente]] |
| [[ESP32]] | Sensores, IoT, redes de nodos, comunicación distribuida | [[Conexión MQTT]], [[ESP-NOW]], [[Obtener Datos ESP]] |
| [[N8N]] | Automatización de flujos, DAGs, dependencias y workflows | [[Ejemplos de Flujos]], [[Utilización de APIs]] |
| [[SurcontrolAcademy]] | Automatización industrial, sensores, actuadores, redes de procesos | TODO |
| [[VHDL]] | Posible relación futura con aceleración hardware y grafos de dependencias | TODO |

---

## 8.4. Conexiones con otras páginas

- **Descripción breve de lo que se va a hacer:**  
  TODO: añadir enlaces cruzados definitivos cuando existan las páginas relacionadas.

| Página / Wiki | Relación | Estado |
|---|---|---|
| [[Métodos Matemáticos]] | Esta hoja pertenece a esa subwiki | TODO |
| [[Optimización]] | Base para mínimos cuadrados y Graph SLAM | TODO |
| [[Matrices]] | Representación matricial de grafos y optimización | TODO |
| [[Transformaciones]] | Poses, SE(2), SE(3), landmarks y SLAM | TODO |
| [[ROS2]] | Integración futura con nodos, navegación y SLAM | TODO |
| [[Gazebo]] | Simulación de mapas y robots para demos | TODO |
| [[OpenCV]] | SLAM visual, matching, detección de lugares | TODO |
| [[ORB-SLAM3]] | Aplicación real de SLAM basado en grafos | TODO |
| [[TFG]] | Proyecto donde pueden aplicarse estas ideas | TODO |
| [[Robot Manipulador]] | Planificación de movimiento y grafos de configuración | TODO |

---

## 8.5. Mini grafo final de conexiones

```mermaid
graph LR
    A[Grafos] --> B[Métodos Matemáticos]
    A --> C[Algoritmos]
    A --> D[Robótica]
    A --> E[Optimización]
    A --> F[Graph SLAM]

    B --> B1[Matrices]
    B --> B2[Transformaciones]
    B --> B3[Mínimos cuadrados]

    C --> C1[BFS]
    C --> C2[DFS]
    C --> C3[Dijkstra]
    C --> C4[A*]

    D --> D1[ROS2]
    D --> D2[Gazebo]
    D --> D3[Robot Manipulador]
    D --> D4[Navegación]

    F --> F1[Loop closure]
    F --> F2[Landmarks]
    F --> F3[ORB-SLAM3]
    F --> F4[TFG]

    E --> E1[Costes]
    E --> E2[Incertidumbre]
    E --> E3[Funciones robustas]
```

---

## 8.6. Siguiente lectura recomendada

Después de esta hoja, se recomienda continuar con:

1. [[Optimización]]
2. [[Matrices]]
3. [[Transformaciones]]
4. [[ROS2]]
5. [[Gazebo]]
6. [[OpenCV]]
7. [[ORB-SLAM3]]
8. [[TFG]]

Si se quiere aplicar directamente en un proyecto:

- [Proyecto final Graph SLAM 2D](TODO)
- [Código del repositorio](TODO)
- [Vídeo demostrativo](TODO)

---

## 8.7. Checklist final de la hoja

- [ ] Tiene explicación introductoria completa.
- [ ] Tiene ficha rápida completada.
- [ ] Tiene requisitos previos enlazados.
- [ ] Tiene mapa mental Mermaid actualizado.
- [ ] Tiene índice revisado.
- [ ] Cada apartado tiene explicación detallada.
- [ ] Cada código previsto existe en el repositorio o está marcado como TODO.
- [ ] Cada imagen existe o está marcada como TODO.
- [ ] Cada vídeo existe o está marcado como TODO.
- [ ] Tiene aplicaciones en proyectos reales.
- [ ] Tiene errores comunes.
- [ ] Tiene resumen rápido.
- [ ] Tiene conexiones con otras páginas.
- [ ] Tiene sección de posibles relaciones con otras disciplinas.
- [ ] Tiene mini grafo final.
- [ ] No inventa enlaces.
- [ ] Está lista para pegar en GitHub Wiki.

---

## 8.8. Notas de mantenimiento

- Mantener los enlaces como `TODO` hasta que existan realmente.
- No duplicar teoría que pertenezca mejor a otra hoja; enlazarla.
- Si se crea una página nueva relacionada, actualizar esta hoja.
- Si se añade código nuevo, actualizar la tabla de códigos y demos.
- Si se graba un vídeo, añadirlo tanto en el apartado correspondiente como en la tabla final.
- Si se añade esta hoja a la Home de Métodos Matemáticos, actualizar también su grafo Mermaid.
- Si esta hoja se vuelve importante para el TFG u ORB-SLAM3, añadir enlace cruzado desde esas páginas.