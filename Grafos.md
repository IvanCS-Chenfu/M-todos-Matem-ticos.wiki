<a id="inicio"></a>

# Grafos

> Hoja explicativa de la subwiki **Métodos Matemáticos** dedicada a la teoría de grafos, sus algoritmos fundamentales y su aplicación en robótica, navegación, planificación, optimización y Graph SLAM.

---

## 📌 Ficha rápida

| Campo | Información |
|---|---|
| Disciplina | Métodos Matemáticos |
| Tema | Grafos |
| Nivel | Básico → Intermedio → Avanzado |
| Requisitos | Álgebra básica, Python básico, matrices y geometría 2D |
| Herramientas | Python, NetworkX, NumPy, SciPy; posteriormente GTSAM/g2o/Ceres |
| Aplicaciones | Rutas, navegación, planificación, optimización, SLAM, percepción y multi-robot |
| Proyecto Final | Graph SLAM 2D integrado |

---

## 🧭 Antes de leer esta página

Conviene tener presentes:

- [Matrices de Transformación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) — composición, inversas y sistemas de referencia, especialmente importante desde el apartado 5.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — Python, organización de código y testing.
- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — integración posterior de algoritmos con sistemas robóticos.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — fuente futura de datos y simulaciones para proyectos.
- [Visión por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — asociación de datos, landmarks, place recognition y SLAM visual.

La teoría específica de esas disciplinas **no se duplicará** aquí. Cuando un concepto externo sea necesario se introducirá brevemente y se enlazará a su wiki canónica.

---

<a id="indice"></a>

## 📑 Índice maestro

1. [1. Fundamentos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos)
   - [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util)
   - [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo)
   - [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos)
   - [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)

2. [2. Representación computacional de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-representacion-computacional-de-grafos)
   - [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)

3. [3. Algoritmos fundamentales en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos)
   - [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
   - [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)
   - [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
   - [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-astar)
   - [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos)
   - [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)
   - [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)
   - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
   - [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-9-flujo-maximo-y-cortes-minimos)
   - [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades)

4. [4. Grafos aplicados a robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-grafos-aplicados-a-robotica)
   - [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-1-por-que-los-grafos-son-importantes-en-robotica)
   - [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)
   - [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)
   - [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)
   - [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [5. Matemáticas para optimización en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
   - [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-7-jacobianos-y-estructura-dispersa)

6. [6. Graph SLAM y SLAM basado en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-6-asociacion-de-datos)
   - [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-8-slam-multi-robot)

7. [7. Herramientas, experimentación y ejercicios](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-herramientas-experimentacion-y-ejercicios)
   - [7.1. Librerías y herramientas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-1-librerias-y-herramientas)
   - [7.2. Ejemplos visuales y ejercicios](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-2-ejemplos-visuales-y-ejercicios)

8. [8. Proyecto Final: Graph SLAM 2D integrado](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-integrado)
   - [8.1. Objetivo y requisitos del Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-1-objetivo-y-requisitos-del-proyecto-final)
   - [8.2. Arquitectura y organización del proyecto](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-2-arquitectura-y-organizacion-del-proyecto)
   - [8.3. Trayectoria real y odometría ruidosa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-3-trayectoria-real-y-odometria-ruidosa)
   - [8.4. Construcción y validación del pose graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-4-construccion-y-validacion-del-pose-graph)
   - [8.5. Cierres de bucle y outliers](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-5-cierres-de-bucle-y-outliers)
   - [8.6. Optimización del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-6-optimizacion-del-grafo)
   - [8.7. Tests, métricas y criterios de éxito](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-7-tests-metricas-y-criterios-de-exito)
   - [8.8. Visualización, informe y demostración](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-8-visualizacion-informe-y-demostracion)
   - [8.9. Conclusiones y ampliaciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-9-conclusiones-y-ampliaciones)


> **Continuación:** **3.6–4.2** en [Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)), **4.3–5.4** en [Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)), **5.5–6.2** en [Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)), **6.3–6.6** en [Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)), **6.7–7.2** en [Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)) y **8.1–8.9** en [Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)).

---

## 🧠 Mapa mental general de la hoja

```mermaid
flowchart LR
    G["Grafos"]
    G --> S1["1. Fundamentos de grafos"]
    click S1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir al apartado 1"
    G --> S2["2. Representación computacional de grafos"]
    click S2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-representacion-computacional-de-grafos" "Ir al apartado 2"
    G --> S3["3. Algoritmos fundamentales en grafos"]
    click S3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir al apartado 3"
    G --> S4["4. Grafos aplicados a robótica"]
    click S4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-grafos-aplicados-a-robotica" "Ir al apartado 4"
    G --> S5["5. Matemáticas para optimización en grafos"]
    click S5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matematicas-para-optimizacion-en-grafos" "Ir al apartado 5"
    G --> S6["6. Graph SLAM y SLAM basado en grafos"]
    click S6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-graph-slam-y-slam-basado-en-grafos" "Ir al apartado 6"
    G --> S7["7. Herramientas, experimentación y ejercicios"]
    click S7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-herramientas-experimentacion-y-ejercicios" "Ir al apartado 7"
    G --> S8["8. Proyecto Final: Graph SLAM 2D integrado"]
    click S8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-integrado" "Ir al apartado 8"
```



<a id="1-fundamentos-de-grafos"></a>

# 1. Fundamentos de grafos

## 📚 Bibliografía y enlaces de interés

- [NetworkX — Introduction](https://networkx.org/documentation/stable/reference/introduction.html) — Define grafos como colecciones de nodos y aristas y resume las decisiones básicas de modelado.
- [NetworkX — Graph types](https://networkx.org/documentation/stable/reference/classes/index.html) — Distingue Graph, DiGraph, MultiGraph y MultiDiGraph y sirve de referencia práctica para los tipos de grafos.
- [MIT OpenCourseWare — Introduction to Algorithms, Unit 5: Graphs](https://ocw.mit.edu/courses/6-006-introduction-to-algorithms-fall-2011/pages/lecture-notes/) — Notas universitarias sobre representación, BFS, DFS y conceptos de grafos que conectan fundamentos con algoritmos.
- [NetworkX — Reference](https://networkx.org/documentation/stable/reference/index.html) — Referencia general de estructuras, algoritmos, álgebra lineal, conversión y dibujo de grafos.

## 🧠 Mapa del apartado 1

```mermaid
flowchart LR
    S1["1. Fundamentos de grafos"]
    S1 --> N1_1["1.1. Qué es un grafo y por qué es útil"]
    S1 --> N1_2["1.2. Elementos básicos de un grafo"]
    S1 --> N1_3["1.3. Tipos de grafos"]
    S1 --> N1_4["1.4. Caminos, ciclos, conectividad y árboles"]
    click N1_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util" "Ir a 1.1"
    click N1_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo" "Ir a 1.2"
    click N1_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos" "Ir a 1.3"
    click N1_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles" "Ir a 1.4"
```


<a id="1-1-que-es-un-grafo-y-por-que-es-util"></a>

## 1.1. Qué es un grafo y por qué es útil

Un grafo es una abstracción para describir entidades y relaciones. La idea poderosa no es el dibujo, sino separar qué elementos existen y cómo se conectan para después poder razonar y ejecutar algoritmos sobre esa estructura.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["1.1. Qué es un grafo y por qué es útil"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 1.1.1. Intuición y problema

Modela un sistema como un conjunto de vértices V y un conjunto de aristas E. Los vértices pueden ser lugares, tareas, personas, poses o estados; las aristas pueden significar carreteras, dependencias, mediciones, restricciones o relaciones semánticas.

### 1.1.2. Definición y estructura

La elección de qué convertir en nodo y qué convertir en arista determina qué preguntas podrá responder el modelo. Un buen grafo conserva las relaciones relevantes y elimina detalles geométricos o físicos que no afectan al problema.

### 1.1.3. Formalización

Una forma compacta de expresar la idea central es:

```math
G=(V,E)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 1.1.4. Ejemplo razonado

Una casa puede convertirse en un grafo topológico: habitaciones como nodos y puertas/pasillos como aristas. Para navegación basta conocer conectividad y costes; no es necesario conservar toda la geometría.

### 1.1.5. Aplicaciones

- redes de transporte
- dependencias de tareas
- navegación robótica
- Graph SLAM
- redes sociales

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Qué es un grafo y por qué es útil** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Pensar que un grafo es solo un dibujo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Suponer que todo nodo es una posición física. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir una arista con un camino geométrico literal. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un grafo es una abstracción para describir entidades y relaciones. La idea poderosa no es el dibujo, sino separar qué elementos existen y cómo se conectan para después poder razonar y ejecutar algoritmos sobre esa estructura.

### 🔗 Conexiones con otros apartados

- [1.2 Elementos básicos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo)
- [2.1 Representación computacional](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)
- [4.1 Grafos en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-1-por-que-los-grafos-son-importantes-en-robotica)
- [6.2 Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Visión por Computador** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Sistemas distribuidos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo)


---


<a id="1-2-elementos-basicos-de-un-grafo"></a>

## 1.2. Elementos básicos de un grafo

Para leer cualquier grafo con precisión hay que distinguir nodos, aristas, vecinos, grado, caminos, ciclos y componentes. Son el vocabulario mínimo sobre el que se construyen los algoritmos posteriores.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["1.2. Elementos básicos de un grafo"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 1.2.1. Intuición y problema

Dos vértices son adyacentes si existe una arista entre ellos. El grado mide cuántas aristas inciden en un nodo; en grafos dirigidos se separa en grado de entrada y de salida. Un camino es una secuencia válida de vértices conectados por aristas.

### 1.2.2. Definición y estructura

Las propiedades locales —grado y vecindad— y las globales —conectividad, componentes y existencia de caminos— responden preguntas distintas. Muchos algoritmos recorren vecindades locales para descubrir propiedades globales.

### 1.2.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 1.2.4. Ejemplo razonado

Si un robot tiene un grafo con zonas A-B-C y B-D, los vecinos de B son A, C y D; su grado es 3. Si desaparece la arista B-C, C podría quedar aislado o conectado por otra ruta.

### 1.2.5. Aplicaciones

- análisis de redes
- detección de componentes
- recorridos BFS/DFS
- planificación topológica

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Elementos básicos de un grafo** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir grado con distancia. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar que en un DiGraph entrada y salida no son equivalentes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Dar por conectado un grafo solo porque muchos nodos tienen grado alto. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Para leer cualquier grafo con precisión hay que distinguir nodos, aristas, vecinos, grado, caminos, ciclos y componentes. Son el vocabulario mínimo sobre el que se construyen los algoritmos posteriores.

### 🔗 Conexiones con otros apartados

- [1.4 Conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
- [3.1 BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
- [3.2 DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)
- [3.7 Union-Find](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Teoría de redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos)


---


<a id="1-3-tipos-de-grafos"></a>

## 1.3. Tipos de grafos

No existe un único tipo de grafo. La dirección, los pesos, las multiaristas y la presencia de ciclos cambian qué propiedades y algoritmos tienen sentido.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["1.3. Tipos de grafos"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 1.3.1. Intuición y problema

Un grafo no dirigido modela relaciones simétricas; un digrafo modela relaciones orientadas. Un grafo ponderado asigna costes o medidas a las aristas. Un multigrafo permite varias relaciones entre el mismo par de nodos.

### 1.3.2. Definición y estructura

La estructura debe reflejar el fenómeno real. Una carretera de doble sentido puede modelarse como arista no dirigida; una calle de sentido único como arista dirigida; dos sensores que miden el mismo par de poses pueden requerir varias restricciones o atributos diferenciados.

### 1.3.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 1.3.4. Ejemplo razonado

En un mapa de navegación, distancia y riesgo pueden almacenarse como atributos distintos. El algoritmo de planificación puede definir un coste combinado en vez de asumir que una arista solo tiene un número.

### 1.3.5. Aplicaciones

- mapas topológicos
- redes de comunicación
- grafos de tareas
- factor graphs
- SLAM

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Tipos de grafos** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar un grafo no dirigido cuando la relación es asimétrica. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Aplicar Dijkstra con pesos negativos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Perder información al colapsar multiaristas que representan sensores distintos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

No existe un único tipo de grafo. La dirección, los pesos, las multiaristas y la presencia de ciclos cambian qué propiedades y algoritmos tienen sentido.

### 🔗 Conexiones con otros apartados

- [2.1 Representación computacional](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)
- [3.5 Bellman-Ford/Floyd-Warshall](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos)
- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- [5.1 Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-1-de-grafos-normales-a-grafos-de-restricciones)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)


---


<a id="1-4-caminos-ciclos-conectividad-y-arboles"></a>

## 1.4. Caminos, ciclos, conectividad y árboles

Los caminos expresan alcanzabilidad; los ciclos permiten volver a un estado previo; las componentes describen qué regiones están conectadas; los árboles proporcionan estructuras conectadas sin ciclos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["1.4. Caminos, ciclos, conectividad y árboles"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 1.4.1. Intuición y problema

Un camino de u a v es una secuencia de aristas válida. Un ciclo comienza y termina en el mismo vértice. Un árbol no dirigido es conexo y acíclico; un bosque es una colección de árboles.

### 1.4.2. Definición y estructura

Los ciclos pueden ser un problema o una fuente de información. En dependencias suelen indicar una contradicción; en SLAM, volver a un lugar conocido crea un ciclo útil que aporta una restricción de cierre.

### 1.4.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 1.4.4. Ejemplo razonado

Una trayectoria odométrica forma inicialmente una cadena. Cuando el robot reconoce un lugar anterior, aparece una arista extra que cierra un ciclo y permite corregir la deriva acumulada.

### 1.4.5. Aplicaciones

- detección de ciclos
- árboles de expansión
- loop closure
- dependencias de tareas

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Caminos, ciclos, conectividad y árboles** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Pensar que todo ciclo es indeseable. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir árbol con cualquier grafo conectado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Asumir que un grafo desconectado no puede procesarse por componentes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Los caminos expresan alcanzabilidad; los ciclos permiten volver a un estado previo; las componentes describen qué regiones están conectadas; los árboles proporcionan estructuras conectadas sin ciclos.

### 🔗 Conexiones con otros apartados

- [3.2 DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)
- [3.6 MST](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)
- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)

### 🌐 Posibles relaciones con otras disciplinas

- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Planificación** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)


---


## 📝 Mini resumen del apartado 1

El apartado **1. Fundamentos de grafos** conecta los siguientes conceptos:
- **1.1. Qué es un grafo y por qué es útil**
- **1.2. Elementos básicos de un grafo**
- **1.3. Tipos de grafos**
- **1.4. Caminos, ciclos, conectividad y árboles**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="2-representacion-computacional-de-grafos"></a>

# 2. Representación computacional de grafos

## 📚 Bibliografía y enlaces de interés

- [NetworkX — Introduction](https://networkx.org/documentation/stable/reference/introduction.html) — Explica la representación de nodos, aristas y atributos en objetos de grafo.
- [NetworkX — Graph types](https://networkx.org/documentation/stable/reference/classes/index.html) — Permite elegir la estructura adecuada según dirección y multiaristas.
- [NetworkX — Reference](https://networkx.org/documentation/stable/reference/index.html) — Incluye conversión, lectura/escritura, álgebra lineal y utilidades de representación.
- [MIT OpenCourseWare — Lecture 13: BFS](https://ocw.mit.edu/courses/6-006-introduction-to-algorithms-fall-2011/resources/lecture-13-breadth-first-search-bfs/) — Revisa listas de adyacencia y su relación directa con recorridos eficientes.

## 🧠 Mapa del apartado 2

```mermaid
flowchart LR
    S2["2. Representación computacional de grafos"]
    S2 --> N2_1["2.1. Cómo representar un grafo en un ordenador"]
    click N2_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador" "Ir a 2.1"
```


<a id="2-1-como-representar-un-grafo-en-un-ordenador"></a>

## 2.1. Cómo representar un grafo en un ordenador

El mismo grafo puede almacenarse como lista de aristas, listas de adyacencia o matrices. La representación elegida afecta memoria, velocidad y facilidad de implementar algoritmos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["2.1. Cómo representar un grafo en un ordenador"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 2.1.1. Intuición y problema

Las listas de adyacencia son eficientes para grafos dispersos y permiten iterar directamente sobre vecinos. Las matrices de adyacencia dan consulta O(1) para saber si existe una arista, pero consumen O(|V|²). Las matrices ponderadas almacenan costes y suelen usar infinito o un valor centinela cuando no existe conexión.

### 2.1.2. Definición y estructura

Para grafos robóticos grandes suele interesar explotar dispersidad: cada pose se conecta con unas pocas poses/landmarks, no con todas. Esta misma idea reaparece en los Jacobianos y Hessianos dispersos de Graph SLAM.

### 2.1.3. Formalización

Una forma compacta de expresar la idea central es:

```math
\text{Memoria matriz}=O(|V|^2),\qquad \text{Memoria lista}=O(|V|+|E|)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 2.1.4. Ejemplo razonado

Un mapa con 100000 poses y solo restricciones entre poses cercanas sería prohibitivo como matriz densa, mientras que una lista de factores/aristas almacena únicamente las conexiones existentes.

### 2.1.5. Aplicaciones

- NetworkX
- serialización de mapas
- BFS/DFS eficientes
- factor graphs dispersos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Cómo representar un grafo en un ordenador** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Elegir matriz densa por comodidad en grafos enormes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar listas de aristas cuando se consultan vecinos continuamente sin índice auxiliar. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Perder atributos de aristas durante conversiones. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El mismo grafo puede almacenarse como lista de aristas, listas de adyacencia o matrices. La representación elegida afecta memoria, velocidad y facilidad de implementar algoritmos.

### 🔗 Conexiones con otros apartados

- [3.1 BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
- [3.3 Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
- [5.7 Estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-7-jacobianos-y-estructura-dispersa)
- [6.2 Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Álgebra lineal** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)


---


## 📝 Mini resumen del apartado 2

El apartado **2. Representación computacional de grafos** conecta los siguientes conceptos:
- **2.1. Cómo representar un grafo en un ordenador**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="3-algoritmos-fundamentales-en-grafos"></a>

# 3. Algoritmos fundamentales en grafos

## 📚 Bibliografía y enlaces de interés

- [MIT OpenCourseWare — Introduction to Algorithms](https://ocw.mit.edu/courses/6-006-introduction-to-algorithms-fall-2011/pages/lecture-notes/) — Incluye BFS, DFS, ordenamiento topológico, caminos mínimos, Dijkstra y Bellman–Ford.
- [NetworkX — Shortest Paths](https://networkx.org/documentation/stable/reference/algorithms/shortest_paths.html) — Referencia de caminos mínimos y selección de algoritmos según pesos y tipo de consulta.
- [NetworkX — Minimum Spanning Tree](https://networkx.org/documentation/stable/reference/algorithms/generated/networkx.algorithms.tree.mst.minimum_spanning_tree.html) — Documenta árboles de expansión mínima mediante Kruskal, Prim y Borůvka.
- [NetworkX — PageRank](https://networkx.org/documentation/stable/reference/algorithms/generated/networkx.algorithms.link_analysis.pagerank_alg.pagerank.html) — Referencia práctica para PageRank y análisis de importancia de nodos.

## 🧠 Mapa del apartado 3

```mermaid
flowchart LR
    S3["3. Algoritmos fundamentales en grafos"]
    S3 --> N3_1["3.1. Búsqueda en anchura: BFS"]
    S3 --> N3_2["3.2. Búsqueda en profundidad: DFS"]
    S3 --> N3_3["3.3. Caminos mínimos con Dijkstra"]
    S3 --> N3_4["3.4. Caminos mínimos con A*"]
    S3 --> N3_5["3.5. Otros algoritmos de caminos mínimos"]
    S3 --> N3_6["3.6. Árboles de expansión mínima: Prim y Kruskal"]
    S3 --> N3_7["3.7. Union-Find y componentes conectadas"]
    S3 --> N3_8["3.8. Grafos dirigidos acíclicos y ordenamiento topológico"]
    S3 --> N3_9["3.9. Flujo máximo y cortes mínimos"]
    S3 --> N3_10["3.10. Centralidad, PageRank y comunidades"]
    click N3_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs" "Ir a 3.1"
    click N3_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs" "Ir a 3.2"
    click N3_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra" "Ir a 3.3"
    click N3_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-astar" "Ir a 3.4"
    click N3_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos" "Ir a 3.5"
    click N3_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal" "Ir a 3.6"
    click N3_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas" "Ir a 3.7"
    click N3_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico" "Ir a 3.8"
    click N3_9 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-9-flujo-maximo-y-cortes-minimos" "Ir a 3.9"
    click N3_10 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades" "Ir a 3.10"
```


<a id="3-1-busqueda-en-anchura-bfs"></a>

## 3.1. Búsqueda en anchura: BFS

BFS explora un grafo por capas de distancia en número de aristas. Es el recorrido natural cuando todas las aristas tienen el mismo coste y queremos descubrir primero los estados más cercanos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.1. Búsqueda en anchura: BFS"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.1.1. Intuición y problema

Usa una cola FIFO. Marca el origen, encola sus vecinos no visitados y repite. El árbol de predecesores permite reconstruir caminos mínimos en número de saltos.

### 3.1.2. Definición y estructura

Con listas de adyacencia cada vértice se procesa una vez y cada arista se inspecciona un número constante de veces, por lo que el coste es O(|V|+|E|).

### 3.1.3. Formalización

Una forma compacta de expresar la idea central es:

```math
T_{\text{BFS}}=O(|V|+|E|)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.1.4. Ejemplo razonado

En un edificio representado como grafo de habitaciones, BFS encuentra el recorrido con menos transiciones entre zonas cuando todas las puertas se consideran equivalentes.

### 3.1.5. Aplicaciones

- alcanzabilidad
- componentes
- caminos no ponderados
- exploración de estados

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Búsqueda en anchura: BFS** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar una pila y pensar que sigue siendo BFS. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Marcar visitado demasiado tarde y encolar el mismo nodo muchas veces. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usarlo como camino mínimo cuando las aristas tienen costes diferentes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

BFS explora un grafo por capas de distancia en número de aristas. Es el recorrido natural cuando todas las aristas tienen el mismo coste y queremos descubrir primero los estados más cercanos.

### 🔗 Conexiones con otros apartados

- [1.2 Vecindad](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo)
- [3.2 DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)
- [3.3 Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
- [4.2 Navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **IA clásica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)


---


<a id="3-2-busqueda-en-profundidad-dfs"></a>

## 3.2. Búsqueda en profundidad: DFS

DFS sigue una rama hasta donde puede antes de retroceder. Es especialmente útil para estructura, ciclos, componentes y ordenamientos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.2. Búsqueda en profundidad: DFS"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.2.1. Intuición y problema

Puede implementarse recursivamente o con una pila explícita. Los tiempos de entrada/salida permiten clasificar relaciones y son fundamentales para topological sort y otros algoritmos.

### 3.2.2. Definición y estructura

Su complejidad con listas de adyacencia también es O(|V|+|E|). La diferencia con BFS no es el coste asintótico sino el orden de exploración y las propiedades que facilita.

### 3.2.3. Formalización

Una forma compacta de expresar la idea central es:

```math
T_{\text{DFS}}=O(|V|+|E|)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.2.4. Ejemplo razonado

En un grafo de dependencias, DFS puede detectar una arista de retorno que revela un ciclo y, por tanto, una dependencia imposible de ordenar.

### 3.2.5. Aplicaciones

- detección de ciclos
- componentes
- ordenamiento topológico
- exploración de laberintos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Búsqueda en profundidad: DFS** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir DFS con un algoritmo de camino mínimo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar recursión profunda sin considerar límite de pila. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No distinguir estados no visitado/en proceso/finalizado al detectar ciclos dirigidos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

DFS sigue una rama hasta donde puede antes de retroceder. Es especialmente útil para estructura, ciclos, componentes y ordenamientos.

### 🔗 Conexiones con otros apartados

- [3.1 BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- [1.4 Ciclos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
- [4.4 Planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Planificación** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Compiladores** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)


---


<a id="3-3-caminos-minimos-con-dijkstra"></a>

## 3.3. Caminos mínimos con Dijkstra

Dijkstra calcula distancias mínimas desde un origen cuando todos los pesos son no negativos. La clave es confirmar siempre el nodo pendiente con menor distancia conocida.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.3. Caminos mínimos con Dijkstra"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.3.1. Intuición y problema

Se mantiene una distancia tentativa d(v) y una cola de prioridad. Al extraer el vértice de menor coste se relajan sus aristas: si pasar por u mejora a v, se actualizan distancia y predecesor.

### 3.3.2. Definición y estructura

La propiedad de pesos no negativos garantiza que una vez extraído el mínimo su distancia ya no puede mejorar por un camino posterior. Con heap binario el coste típico es O((|V|+|E|)log|V|).

### 3.3.3. Formalización

Una forma compacta de expresar la idea central es:

```math
d(v)\leftarrow \min\left(d(v),\,d(u)+w(u,v)\right)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.3.4. Ejemplo razonado

En un mapa topológico, cada pasillo puede ponderarse por tiempo, longitud o energía. Dijkstra devuelve la ruta de coste acumulado mínimo, no necesariamente la de menos aristas.

### 3.3.5. Aplicaciones

- navegación
- routing
- mapas topológicos
- costes energéticos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Caminos mínimos con Dijkstra** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar pesos negativos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir coste local mínimo con decisión greedy sin relajación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No guardar predecesores y después no poder reconstruir la ruta. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Dijkstra calcula distancias mínimas desde un origen cuando todos los pesos son no negativos. La clave es confirmar siempre el nodo pendiente con menor distancia conocida.

### 🔗 Conexiones con otros apartados

- [3.4 A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-astar)
- [3.5 Bellman-Ford](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos)
- [4.2 Navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)
- 8 Proyecto Final

### 🌐 Posibles relaciones con otras disciplinas

- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Logística** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-astar)


---


<a id="3-4-caminos-minimos-con-astar"></a>

## 3.4. Caminos mínimos con A*

A* añade una heurística al coste ya recorrido para priorizar estados que parecen acercarse al objetivo. Puede explorar mucho menos que Dijkstra si la heurística informa bien.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.4. Caminos mínimos con A*"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.4.1. Intuición y problema

Ordena la frontera mediante f(n)=g(n)+h(n), donde g es el coste acumulado y h estima el coste restante. Si h es admisible no sobreestima el coste real; con condiciones apropiadas se conserva optimalidad.

### 3.4.2. Definición y estructura

Una heurística demasiado débil aproxima Dijkstra; una heurística agresiva puede acelerar pero perder garantías. En grids, la elección depende del movimiento permitido y del coste real.

### 3.4.3. Formalización

Una forma compacta de expresar la idea central es:

```math
f(n)=g(n)+h(n)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.4.4. Ejemplo razonado

En un costmap 2D, la distancia euclídea o Manhattan puede guiar la búsqueda. Nav2 ofrece planificadores A* y Hybrid-A* que añaden restricciones y costes robóticos.

### 3.4.5. Aplicaciones

- navegación móvil
- costmaps
- Hybrid-A*
- planificación de rutas

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Caminos mínimos con A*** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar una heurística que sobreestima y asumir optimalidad. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Comparar h en unidades distintas al coste g. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ignorar restricciones cinemáticas del robot. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

A* añade una heurística al coste ya recorrido para priorizar estados que parecen acercarse al objetivo. Puede explorar mucho menos que Dijkstra si la heurística informa bien.

### 🔗 Conexiones con otros apartados

- [3.3 Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
- [4.2 Navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)
- [4.3 Planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)
- ROS2/Nav2

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica móvil** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos)


---


<a id="3-5-otros-algoritmos-de-caminos-minimos"></a>

## 3.5. Otros algoritmos de caminos mínimos

No todos los problemas encajan en Dijkstra o A*. Bellman–Ford admite pesos negativos y Floyd–Warshall calcula caminos mínimos entre todos los pares en una formulación dinámica.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.5. Otros algoritmos de caminos mínimos"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.5.1. Intuición y problema

Bellman–Ford relaja todas las aristas repetidamente y puede detectar ciclos de peso negativo. Floyd–Warshall actualiza una matriz de distancias permitiendo progresivamente nuevos vértices intermedios.

### 3.5.2. Definición y estructura

Bellman–Ford cuesta O(|V||E|); Floyd–Warshall O(|V|³), por lo que la estructura y el tipo de consulta determinan cuál tiene sentido.

### 3.5.3. Formalización

Una forma compacta de expresar la idea central es:

```math
D_{ij}^{(k)}=\min\left(D_{ij}^{(k-1)},D_{ik}^{(k-1)}+D_{kj}^{(k-1)}\right)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.5.4. Ejemplo razonado

Una red de costes puede incluir bonificaciones modeladas como pesos negativos; Bellman–Ford es apropiado si no hay ciclo negativo alcanzable. Para redes pequeñas y densas, Floyd–Warshall facilita consultas all-pairs.

### 3.5.5. Aplicaciones

- routing con pesos negativos
- análisis all-pairs
- detección de ciclos negativos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Otros algoritmos de caminos mínimos** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Aplicar Dijkstra a pesos negativos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar Floyd–Warshall en grafos gigantes sin evaluar memoria y coste. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Interpretar un ciclo negativo como una ruta física válida sin revisar el modelo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

No todos los problemas encajan en Dijkstra o A*. Bellman–Ford admite pesos negativos y Floyd–Warshall calcula caminos mínimos entre todos los pares en una formulación dinámica.

### 🔗 Conexiones con otros apartados

- [3.3 Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- [2.1 Representación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)

### 🌐 Posibles relaciones con otras disciplinas

- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Investigación operativa** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)


---


## ➡️ Continuación de la hoja

### [Grafos (2) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

- **3.6–4.2.** Árboles de expansión mínima: Prim y Kruskal → Grafos para navegación.

### [Grafos (3) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

- **4.3–5.4.** Grafos para planificación de movimiento → Incertidumbre, covarianza y matriz de información.

### [Grafos (4) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

- **5.5–6.2.** Priors y anclaje del grafo → Pose Graph SLAM.

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

- **6.3–6.6.** Loop closure o cierre de bucle → Asociación de datos.

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))

- **6.7–7.2.** Funciones robustas → Ejemplos visuales y ejercicios.

### [Grafos (7) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))

- **8.1–8.9.** Objetivo y requisitos del Proyecto Final → Conclusiones y ampliaciones.

> **Siguiente lectura recomendada:** [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)

---

[⬆️ Volver al índice maestro](#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
