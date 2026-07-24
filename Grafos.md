<a id="grafos"></a>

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
| Proyecto relacionado | ORB-SLAM3, ROS2, Gazebo, OpenCV, Robot Manipulador |
| Estado del código | TODO |
| Estado de imágenes | TODO |
| Estado de vídeos | TODO |

---

## 🧭 Antes de leer esta página

Te recomiendo haber leído o tener presentes estos conceptos:

- Métodos Matemáticos
- Matrices
- Transformaciones
- Optimización
- ROS2
- Gazebo
- OpenCV
- Robot Manipulador
- ORB-SLAM3

Estos conceptos son útiles porque los grafos aparecerán tanto como estructuras matemáticas abstractas como en problemas reales de robótica: rutas, planificación, mapas, percepción, SLAM y optimización.

---

## 📑 Índice

1. [Fundamentos de grafos](#1-fundamentos-de-grafos)
   - [1.1. Qué es un grafo y por qué es útil](#1-1-que-es-un-grafo-y-por-que-es-util)
   - [1.2. Elementos básicos de un grafo](#1-2-elementos-basicos-de-un-grafo)
   - [1.3. Tipos de grafos](#1-3-tipos-de-grafos)
   - [1.4. Caminos, ciclos, conectividad y árboles](#1-4-caminos-ciclos-conectividad-y-arboles)

2. [Representación computacional de grafos](#2-representacion-computacional-de-grafos)
   - [2.1. Cómo representar un grafo en un ordenador](#2-1-como-representar-un-grafo-en-un-ordenador)

3. [Algoritmos fundamentales en grafos](#3-algoritmos-fundamentales-en-grafos)
   - [3.1. Búsqueda en anchura: BFS](#3-1-busqueda-en-anchura-bfs)
   - [3.2. Búsqueda en profundidad: DFS](#3-2-busqueda-en-profundidad-dfs)
   - [3.3. Caminos mínimos con Dijkstra](#3-3-caminos-minimos-con-dijkstra)
   - [3.4. Caminos mínimos con A*](#3-4-caminos-minimos-con-a-star)
   - [3.5. Otros algoritmos de caminos mínimos](#3-5-otros-algoritmos-de-caminos-minimos)
   - [3.6. Árboles de expansión mínima: Prim y Kruskal](#3-6-arboles-de-expansion-minima-prim-y-kruskal)
   - [3.7. Union-Find y componentes conectadas](#3-7-union-find-y-componentes-conectadas)
   - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
   - [3.9. Flujo máximo y cortes mínimos](#3-9-flujo-maximo-y-cortes-minimos)
   - [3.10. Centralidad, PageRank y comunidades](#3-10-centralidad-pagerank-y-comunidades)

4. [Grafos aplicados a robótica](#4-grafos-aplicados-a-robotica)
   - [4.1. Por qué los grafos son importantes en robótica](#4-1-por-que-los-grafos-son-importantes-en-robotica)
   - [4.2. Grafos para navegación](#4-2-grafos-para-navegacion)
   - [4.3. Grafos para planificación de movimiento](#4-3-grafos-para-planificacion-de-movimiento)
   - [4.4. Grafos para planificación de tareas](#4-4-grafos-para-planificacion-de-tareas)
   - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
   - [6.5. Error de observación pose-landmark](#6-5-error-de-observacion-pose-landmark)
   - [6.6. Asociación de datos](#6-6-asociacion-de-datos)
   - [6.7. Funciones robustas](#6-7-funciones-robustas)
   - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)

7. [Herramientas, ejercicios y proyecto final](#7-herramientas-ejercicios-y-proyecto-final)
   - [7.1. Librerías y herramientas de optimización de grafos](#7-1-librerias-y-herramientas-de-optimizacion-de-grafos)
   - [7.2. Ejemplos visuales y ejercicios básicos](#7-2-ejemplos-visuales-y-ejercicios-basicos)
   - [7.3. Proyecto final: Graph SLAM 2D guiado](#7-3-proyecto-final-graph-slam-2d-guiado)

8. [Resumen, códigos y conexiones](#8-resumen-codigos-y-conexiones)
   - [8.1. Ideas principales](#8-1-ideas-principales)
   - [8.2. Tabla de códigos y demos](#8-2-tabla-de-codigos-y-demos)
   - [8.3. Conexiones con otras páginas](#8-3-conexiones-con-otras-paginas)
   - [8.4. Posibles relaciones con otras disciplinas](#8-4-posibles-relaciones-con-otras-disciplinas)

---

## 🧠 Mapa mental general de la hoja

> Este mapa está escrito con `flowchart LR` para que se lea de izquierda a derecha.  
> Los nodos incluyen enlaces mediante `click` usando URLs absolutas hacia esta página. Esto evita que GitHub resuelva los enlaces dentro del visor interno de Mermaid (`viewscreen.githubusercontent.com`).  
> Para verlo mejor en GitHub, abre el diagrama con el botón de ampliar del visor Mermaid y usa zoom/desplazamiento.  
> Si copias esta hoja a otra URL o cambias el slug de la página, sustituye la base `https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos` en los enlaces `click`.

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    G([Grafos])

    subgraph SG8["8. Resumen, códigos y conexiones"]
        direction LR
        S8N["8. Resumen, códigos y conexiones"]
        S8_1["8.1. Ideas principales"]
        S8N --> S8_1
        S8_2["8.2. Tabla de códigos y demos"]
        S8_1 --> S8_2
        S8_3["8.3. Conexiones con otras páginas"]
        S8_2 --> S8_3
        S8_4["8.4. Posibles relaciones con otras disciplinas"]
        S8_3 --> S8_4
    end

    subgraph SG7["7. Herramientas, ejercicios y proyecto final"]
        direction LR
        S7N["7. Herramientas, ejercicios y proyecto final"]
        S7_1["7.1. Librerías<br/>y herramientas de optimización de grafos"]
        S7N --> S7_1
        S7_2["7.2. Ejemplos visuales<br/>y ejercicios básicos"]
        S7_1 --> S7_2
        S7_3["7.3. Proyecto final:<br/>Graph SLAM 2D guiado"]
        S7_2 --> S7_3
    end

    subgraph SG6["6. Graph SLAM y SLAM basado en grafos"]
        direction LR
        S6N["6. Graph SLAM y SLAM basado en grafos"]
        S6_1["6.1. Introducción a SLAM"]
        S6N --> S6_1
        S6_2["6.2. Pose Graph SLAM"]
        S6_1 --> S6_2
        S6_3["6.3. Loop closure o cierre de bucle"]
        S6_2 --> S6_3
        S6_4["6.4. Landmarks en SLAM"]
        S6_3 --> S6_4
        S6_5["6.5. Error de observación pose-landmark"]
        S6_4 --> S6_5
        S6_6["6.6. Asociación de datos"]
        S6_5 --> S6_6
        S6_7["6.7. Funciones robustas"]
        S6_6 --> S6_7
        S6_8["6.8. SLAM multi-robot"]
        S6_7 --> S6_8
    end

    subgraph SG5["5. Matemáticas para optimización en grafos"]
        direction LR
        S5N["5. Matemáticas para optimización en grafos"]
        S5_1["5.1. De grafos normales a grafos de restricciones"]
        S5N --> S5_1
        S5_2["5.2. Variables, mediciones, predicciones<br/>y errores"]
        S5_1 --> S5_2
        S5_3["5.3. Funciones de coste<br/>y mínimos cuadrados"]
        S5_2 --> S5_3
        S5_4["5.4. Incertidumbre, covarianza<br/>y matriz de información"]
        S5_3 --> S5_4
        S5_5["5.5. Priors y anclaje del grafo"]
        S5_4 --> S5_5
        S5_6["5.6. Optimización no lineal"]
        S5_5 --> S5_6
        S5_7["5.7. Jacobianos y estructura dispersa"]
        S5_6 --> S5_7
    end

    subgraph SG4["4. Grafos aplicados a robótica"]
        direction LR
        S4N["4. Grafos aplicados a robótica"]
        S4_1["4.1. Por qué los grafos son importantes en robótica"]
        S4N --> S4_1
        S4_2["4.2. Grafos para navegación"]
        S4_1 --> S4_2
        S4_3["4.3. Grafos para planificación de movimiento"]
        S4_2 --> S4_3
        S4_4["4.4. Grafos para planificación de tareas"]
        S4_3 --> S4_4
        S4_5["4.5. Grafos de conocimiento<br/>y grafos semánticos"]
        S4_4 --> S4_5
    end

    subgraph SG3["3. Algoritmos fundamentales en grafos"]
        direction LR
        S3N["3. Algoritmos fundamentales en grafos"]
        S3_1["3.1. Búsqueda en anchura: BFS"]
        S3N --> S3_1
        S3_2["3.2. Búsqueda en profundidad: DFS"]
        S3_1 --> S3_2
        S3_3["3.3. Caminos mínimos con Dijkstra"]
        S3_2 --> S3_3
        S3_4["3.4. Caminos mínimos con A*"]
        S3_3 --> S3_4
        S3_5["3.5. Otros algoritmos de caminos mínimos"]
        S3_4 --> S3_5
        S3_6["3.6. Árboles de expansión mínima:<br/>Prim y Kruskal"]
        S3_5 --> S3_6
        S3_7["3.7. Union-Find<br/>y componentes conectadas"]
        S3_6 --> S3_7
        S3_8["3.8. Grafos dirigidos acíclicos<br/>y ordenamiento topológico"]
        S3_7 --> S3_8
        S3_9["3.9. Flujo máximo y cortes mínimos"]
        S3_8 --> S3_9
        S3_10["3.10. Centralidad, PageRank<br/>y comunidades"]
        S3_9 --> S3_10
    end

    subgraph SG2["2. Representación computacional de grafos"]
        direction LR
        S2N["2. Representación computacional de grafos"]
        S2_1["2.1. Cómo representar un grafo en un ordenador"]
        S2N --> S2_1
    end

    subgraph SG1["1. Fundamentos de grafos"]
        direction LR
        S1N["1. Fundamentos de grafos"]
        S1_1["1.1. Qué es un grafo y por qué es útil"]
        S1N --> S1_1
        S1_2["1.2. Elementos básicos de un grafo"]
        S1_1 --> S1_2
        S1_3["1.3. Tipos de grafos"]
        S1_2 --> S1_3
        S1_4["1.4. Caminos, ciclos, conectividad<br/>y árboles"]
        S1_3 --> S1_4
    end

    G --> S8N
    G --> S7N
    G --> S6N
    G --> S5N
    G --> S4N
    G --> S3N
    G --> S2N
    G --> S1N

    classDef root fill:#f3f0ff,stroke:#6f42c1,stroke-width:2px;
    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;
    class G root;
    class S1N section;
    class S1_1 item;
    class S1_2 item;
    class S1_3 item;
    class S1_4 item;
    class S2N section;
    class S2_1 item;
    class S3N section;
    class S3_1 item;
    class S3_2 item;
    class S3_3 item;
    class S3_4 item;
    class S3_5 item;
    class S3_6 item;
    class S3_7 item;
    class S3_8 item;
    class S3_9 item;
    class S3_10 item;
    class S4N section;
    class S4_1 item;
    class S4_2 item;
    class S4_3 item;
    class S4_4 item;
    class S4_5 item;
    class S5N section;
    class S5_1 item;
    class S5_2 item;
    class S5_3 item;
    class S5_4 item;
    class S5_5 item;
    class S5_6 item;
    class S5_7 item;
    class S6N section;
    class S6_1 item;
    class S6_2 item;
    class S6_3 item;
    class S6_4 item;
    class S6_5 item;
    class S6_6 item;
    class S6_7 item;
    class S6_8 item;
    class S7N section;
    class S7_1 item;
    class S7_2 item;
    class S7_3 item;
    class S8N section;
    class S8_1 item;
    class S8_2 item;
    class S8_3 item;
    class S8_4 item;
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#grafos" "Ir a Grafos"
    click S1N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click S1_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util" "Ir a 1.1. Qué es un grafo y por qué es útil"
    click S1_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo" "Ir a 1.2. Elementos básicos de un grafo"
    click S1_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos" "Ir a 1.3. Tipos de grafos"
    click S1_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles" "Ir a 1.4. Caminos, ciclos, conectividad y árboles"
    click S2N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-representacion-computacional-de-grafos" "Ir a 2. Representación computacional de grafos"
    click S2_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador" "Ir a 2.1. Cómo representar un grafo en un ordenador"
    click S3N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click S3_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs" "Ir a 3.1. Búsqueda en anchura: BFS"
    click S3_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs" "Ir a 3.2. Búsqueda en profundidad: DFS"
    click S3_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra" "Ir a 3.3. Caminos mínimos con Dijkstra"
    click S3_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-a-star" "Ir a 3.4. Caminos mínimos con A*"
    click S3_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos" "Ir a 3.5. Otros algoritmos de caminos mínimos"
    click S3_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-6-arboles-de-expansion-minima-prim-y-kruskal" "Ir a 3.6. Árboles de expansión mínima: Prim y Kruskal"
    click S3_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-7-union-find-y-componentes-conectadas" "Ir a 3.7. Union-Find y componentes conectadas"
    click S3_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico" "Ir a 3.8. Grafos dirigidos acíclicos y ordenamiento topológico"
    click S3_9 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-9-flujo-maximo-y-cortes-minimos" "Ir a 3.9. Flujo máximo y cortes mínimos"
    click S3_10 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-10-centralidad-pagerank-y-comunidades" "Ir a 3.10. Centralidad, PageRank y comunidades"
    click S4N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-grafos-aplicados-a-robotica" "Ir a 4. Grafos aplicados a robótica"
    click S4_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-1-por-que-los-grafos-son-importantes-en-robotica" "Ir a 4.1. Por qué los grafos son importantes en robótica"
    click S4_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-2-grafos-para-navegacion" "Ir a 4.2. Grafos para navegación"
    click S4_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-3-grafos-para-planificacion-de-movimiento" "Ir a 4.3. Grafos para planificación de movimiento"
    click S4_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-4-grafos-para-planificacion-de-tareas" "Ir a 4.4. Grafos para planificación de tareas"
    click S4_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-5-grafos-de-conocimiento-y-grafos-semanticos" "Ir a 4.5. Grafos de conocimiento y grafos semánticos"
    click S5N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-matematicas-para-optimizacion-en-grafos" "Ir a 5. Matemáticas para optimización en grafos"
    click S5_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-1-de-grafos-normales-a-grafos-de-restricciones" "Ir a 5.1. De grafos normales a grafos de restricciones"
    click S5_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-2-variables-mediciones-predicciones-y-errores" "Ir a 5.2. Variables, mediciones, predicciones y errores"
    click S5_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-3-funciones-de-coste-y-minimos-cuadrados" "Ir a 5.3. Funciones de coste y mínimos cuadrados"
    click S5_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-4-incertidumbre-covarianza-y-matriz-de-informacion" "Ir a 5.4. Incertidumbre, covarianza y matriz de información"
    click S5_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-5-priors-y-anclaje-del-grafo" "Ir a 5.5. Priors y anclaje del grafo"
    click S5_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-6-optimizacion-no-lineal" "Ir a 5.6. Optimización no lineal"
    click S5_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#5-7-jacobianos-y-estructura-dispersa" "Ir a 5.7. Jacobianos y estructura dispersa"
    click S6N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-graph-slam-y-slam-basado-en-grafos" "Ir a 6. Graph SLAM y SLAM basado en grafos"
    click S6_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-1-introduccion-a-slam" "Ir a 6.1. Introducción a SLAM"
    click S6_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-2-pose-graph-slam" "Ir a 6.2. Pose Graph SLAM"
    click S6_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-3-loop-closure-o-cierre-de-bucle" "Ir a 6.3. Loop closure o cierre de bucle"
    click S6_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-4-landmarks-en-slam" "Ir a 6.4. Landmarks en SLAM"
    click S6_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-5-error-de-observacion-pose-landmark" "Ir a 6.5. Error de observación pose-landmark"
    click S6_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-6-asociacion-de-datos" "Ir a 6.6. Asociación de datos"
    click S6_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-7-funciones-robustas" "Ir a 6.7. Funciones robustas"
    click S6_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-8-slam-multi-robot" "Ir a 6.8. SLAM multi-robot"
    click S7N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#7-herramientas-ejercicios-y-proyecto-final" "Ir a 7. Herramientas, ejercicios y proyecto final"
    click S7_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#7-1-librerias-y-herramientas-de-optimizacion-de-grafos" "Ir a 7.1. Librerías y herramientas de optimización de grafos"
    click S7_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#7-2-ejemplos-visuales-y-ejercicios-basicos" "Ir a 7.2. Ejemplos visuales y ejercicios básicos"
    click S7_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#7-3-proyecto-final-graph-slam-2d-guiado" "Ir a 7.3. Proyecto final: Graph SLAM 2D guiado"
    click S8N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#8-resumen-codigos-y-conexiones" "Ir a 8. Resumen, códigos y conexiones"
    click S8_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#8-1-ideas-principales" "Ir a 8.1. Ideas principales"
    click S8_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#8-2-tabla-de-codigos-y-demos" "Ir a 8.2. Tabla de códigos y demos"
    click S8_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#8-3-conexiones-con-otras-paginas" "Ir a 8.3. Conexiones con otras páginas"
    click S8_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#8-4-posibles-relaciones-con-otras-disciplinas" "Ir a 8.4. Posibles relaciones con otras disciplinas"
```

---

## 🧩 Convención para los apartados

Cada apartado seguirá esta estructura mínima mientras se va completando la hoja:

- **Descripción breve:** qué se va a explicar.
- **Código previsto:** script o demo que se realizará.
- **GUI / resultado visual:** qué debería mostrar la ventana, figura o animación.
- **Vídeo:** si conviene grabar una demo.
- **Imágenes:** capturas o figuras para insertar en la wiki.
- **Conexiones recomendadas:** enlaces internos o relaciones futuras con otras hojas.

---

<a id="1-fundamentos-de-grafos"></a>

# 1. Fundamentos de grafos

Base conceptual de la hoja: qué es un grafo, qué elementos lo componen, qué tipos existen y cómo leer caminos, ciclos, conectividad y árboles.

## Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    G([Grafos])
    SEC1["1. Fundamentos de grafos"]
    G --> SEC1
    SEC1 --> SEC1_1["1.1. Qué es un grafo y por qué es útil"]
    SEC1 --> SEC1_2["1.2. Elementos básicos de un grafo"]
    SEC1 --> SEC1_3["1.3. Tipos de grafos"]
    SEC1 --> SEC1_4["1.4. Caminos, ciclos, conectividad<br/>y árboles"]

    classDef root fill:#f3f0ff,stroke:#6f42c1,stroke-width:2px;
    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;
    class G root;
    class SEC1 section;
    class SEC1_1 item;
    class SEC1_2 item;
    class SEC1_3 item;
    class SEC1_4 item;
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#grafos" "Ir a Grafos"
    click SEC1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click SEC1_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util" "Ir a 1.1. Qué es un grafo y por qué es útil"
    click SEC1_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo" "Ir a 1.2. Elementos básicos de un grafo"
    click SEC1_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos" "Ir a 1.3. Tipos de grafos"
    click SEC1_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles" "Ir a 1.4. Caminos, ciclos, conectividad y árboles"
```

<a id="1-1-que-es-un-grafo-y-por-que-es-util"></a>

## 1.1. Qué es un grafo y por qué es útil

> Un **grafo** es una estructura matemática que permite representar **entidades** y **relaciones** entre entidades. Su utilidad no está solo en dibujar conexiones, sino en poder aplicar algoritmos, razonamiento y optimización sobre esas conexiones.

---

### Mapa del apartado

```mermaid
flowchart LR
    SEC1["1. Fundamentos de grafos"] --> A[1.1. Qué es un grafo]
    A --> B[Nodos]
    A --> C[Aristas]
    A --> D[Relaciones]
    A --> E[Algoritmos]
    A --> F[Robótica]
    A --> H[Graph SLAM]

    B --> B1[Entidades]
    C --> C1[Conexiones]
    D --> D1[Dependencias]
    E --> E1[Cálculo sobre relaciones]
    F --> F1[Navegación y planificación]
    H --> H1[Optimización de restricciones]

    click SEC1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util" "Ir a 1.1"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo" "Ir a 1.2"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a algoritmos"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-grafos-aplicados-a-robotica" "Ir a grafos aplicados a robótica"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-graph-slam-y-slam-basado-en-grafos" "Ir a Graph SLAM"
```

---

### Objetivo del apartado

El objetivo de este apartado es entender la idea más básica y más importante de toda la hoja:

> **Un grafo sirve para representar cosas conectadas entre sí y poder razonar matemáticamente sobre esas conexiones.**

En este primer apartado todavía no nos interesa entrar en algoritmos, fórmulas avanzadas ni optimización. Lo importante es construir una intuición sólida:

- qué representa un nodo,
- qué representa una arista,
- por qué un grafo puede modelar problemas reales,
- por qué los grafos son útiles en informática, robótica, visión, planificación y SLAM,
- y por qué un grafo es más que un simple dibujo.

---

### 1.1.1. Idea intuitiva de grafo

Un grafo puede imaginarse como un conjunto de **puntos** unidos por **líneas**.

- Los puntos se llaman **nodos** o **vértices**.
- Las líneas se llaman **aristas**.

De forma muy simple:

```text
Nodo   = una entidad, cosa, lugar, estado o variable
Arista = una relación, conexión, transición o restricción
```

Por ejemplo, si queremos representar varias habitaciones de una casa, cada habitación puede ser un nodo:

```text
Entrada
Pasillo
Cocina
Salón
Habitación
```

Y cada conexión física entre habitaciones puede ser una arista:

```text
Entrada --- Pasillo --- Cocina
              |
            Salón
              |
          Habitación
```

En este caso, el grafo representa la **conectividad** de la casa. No está dibujando necesariamente la geometría exacta de las habitaciones, sino qué zonas están conectadas entre sí.

> **Idea clave:**  
> Un grafo simplifica un sistema real quedándose con lo importante: las entidades y sus relaciones.

---

### 1.1.2. Definición básica

Matemáticamente, un grafo suele representarse como:

```math
G = (V, E)
```

Donde:

- `G` es el grafo.
- `V` es el conjunto de vértices o nodos.
- `E` es el conjunto de aristas o conexiones.

Por ejemplo:

```math
V = \{Entrada, Pasillo, Cocina, Salón, Habitación\}
```

```math
E = \{(Entrada, Pasillo), (Pasillo, Cocina), (Pasillo, Salón), (Salón, Habitación)\}
```

Esto significa que el grafo tiene cinco nodos y cuatro relaciones directas.

La misma información puede verse como dibujo, como lista o como estructura matemática. Esa es una idea fundamental: el dibujo ayuda a entender, pero el grafo existe como estructura de datos y como objeto matemático.

---

### 1.1.3. Qué puede representar un nodo

Un nodo puede representar muchas cosas distintas según el problema.

| Contexto | Qué puede representar un nodo |
|---|---|
| Red social | Una persona |
| Mapa de carreteras | Una ciudad o cruce |
| Web | Una página web |
| Robótica móvil | Una posición o una habitación |
| Manipulador robótico | Una configuración articular |
| Planificación | Una acción o un estado |
| Visión por computador | Un objeto o característica visual |
| SLAM | Una pose del robot o un landmark |
| Grafos de conocimiento | Un concepto, objeto o lugar |

Lo importante no es el nombre del nodo, sino qué papel cumple dentro del problema.

Por ejemplo, en navegación robótica:

```text
Nodo = lugar del mapa
```

Pero en Pose Graph SLAM:

```text
Nodo = pose del robot en un instante concreto
```

Y en un grafo semántico:

```text
Nodo = objeto, lugar o concepto
```

> **Idea clave:**  
> Un nodo no tiene significado universal. Su significado depende del problema que estamos modelando.

---

### 1.1.4. Qué puede representar una arista

Una arista representa una relación entre dos nodos.

Esa relación puede tener muchos significados distintos.

| Contexto | Qué puede representar una arista |
|---|---|
| Red social | Amistad o seguimiento |
| Mapa | Carretera, pasillo o conexión física |
| Web | Enlace entre páginas |
| Planificación | Dependencia entre tareas |
| Robótica móvil | Camino transitable entre lugares |
| Manipulador | Movimiento posible entre configuraciones |
| SLAM | Medición relativa entre poses |
| Grafo semántico | Relación de significado entre objetos |

Ejemplos:

```text
A --- B
```

Puede significar:

- A está conectado con B.
- Se puede ir de A a B.
- A depende de B.
- A observa a B.
- A tiene una medición relativa con B.
- A está relacionado semánticamente con B.

En grafos más avanzados, las aristas pueden tener información adicional:

- peso,
- dirección,
- coste,
- distancia,
- tiempo,
- incertidumbre,
- probabilidad,
- tipo de relación,
- confianza de una medición.

Por eso, una arista no siempre es simplemente una línea. En muchas aplicaciones, una arista contiene información matemática muy importante.

---

### 1.1.5. Un grafo no es solo un dibujo

Es habitual empezar pensando que un grafo es un dibujo de puntos y líneas. Esa intuición es útil, pero incompleta.

Un grafo es útil porque permite responder preguntas.

Por ejemplo, dado este grafo:

```text
Entrada --- Pasillo --- Cocina
              |
            Salón
              |
          Habitación
```

Podemos preguntarnos:

- ¿Existe un camino desde la entrada hasta la cocina?
- ¿Cuál es la ruta más corta hasta la habitación?
- ¿Qué nodo conecta más zonas de la casa?
- ¿Qué pasa si el pasillo queda bloqueado?
- ¿Hay alguna zona desconectada?
- ¿Qué ruta debería seguir un robot?

Estas preguntas ya no son solo visuales. Son preguntas que se pueden resolver con algoritmos.

Por eso, una idea importante de esta hoja será:

> **Un grafo convierte un problema de relaciones en un problema calculable.**

---

### 1.1.6. Ejemplos sencillos de grafos en problemas reales

#### Ejemplo 1: red social

En una red social:

```text
Nodo   = persona
Arista = relación de amistad o seguimiento
```

Un grafo permite estudiar:

- quién está conectado con quién,
- qué personas son más influyentes,
- qué comunidades existen,
- qué usuarios hacen de puente entre grupos.

---

#### Ejemplo 2: mapa de ciudades

En un mapa de ciudades:

```text
Nodo   = ciudad
Arista = carretera
Peso   = distancia, tiempo o coste
```

Con este grafo se pueden calcular rutas:

- camino más corto,
- camino más rápido,
- camino más barato,
- ruta evitando carreteras bloqueadas.

---

#### Ejemplo 3: dependencias entre tareas

En planificación:

```text
Nodo   = tarea
Arista = dependencia
```

Ejemplo:

```text
Comprar piezas --> Montar robot --> Cablear --> Programar --> Probar
```

Este tipo de grafo permite saber en qué orden deben hacerse las tareas.

---

#### Ejemplo 4: navegación de un robot

En robótica móvil:

```text
Nodo   = lugar del entorno
Arista = camino transitable
Peso   = distancia, tiempo, riesgo o energía
```

Ejemplo:

```text
Base de carga --- Pasillo --- Laboratorio
                      |
                   Almacén
```

Un robot podría usar este grafo para decidir cómo ir desde la base de carga hasta el laboratorio.

---

#### Ejemplo 5: Graph SLAM

En Graph SLAM:

```text
Nodo   = pose del robot
Arista = medición relativa entre poses
Peso   = confianza de la medición
```

Ejemplo:

```text
x1 --- x2 --- x3 --- x4
```

Cada `x_i` representa una pose del robot en un instante. Cada arista representa una medición, por ejemplo odometría, scan matching o una restricción de loop closure.

Aquí el grafo no solo sirve para buscar caminos. Sirve para **optimizar** la trayectoria estimada del robot.

---

### 1.1.7. Por qué los grafos son importantes en matemáticas e informática

Los grafos son importantes porque aparecen en muchísimos problemas donde hay relaciones.

Algunos ejemplos:

- redes de transporte,
- redes eléctricas,
- redes sociales,
- internet,
- planificación de proyectos,
- inteligencia artificial,
- robótica,
- visión por computador,
- optimización,
- sistemas distribuidos,
- bases de conocimiento,
- navegación,
- SLAM.

La ventaja de estudiar grafos es que muchos problemas distintos pueden resolverse con ideas parecidas.

Por ejemplo:

| Pregunta | Algoritmo o concepto relacionado |
|---|---|
| ¿Puedo llegar de A a B? | BFS, DFS, conectividad |
| ¿Cuál es el camino más corto? | Dijkstra, A* |
| ¿Hay ciclos? | DFS, detección de ciclos |
| ¿Qué tareas van antes que otras? | Ordenamiento topológico |
| ¿Qué nodo es más importante? | Centralidad, PageRank |
| ¿Cómo conecto todo con coste mínimo? | Prim, Kruskal |
| ¿Cómo ajusto mediciones contradictorias? | Optimización de grafos |
| ¿Cómo corrijo la deriva de un robot? | Graph SLAM |

Esto hace que los grafos sean una herramienta transversal: aprender grafos ayuda a entender muchas otras disciplinas.

---

### 1.1.8. Por qué los grafos son importantes en robótica

En robótica, los grafos son especialmente útiles porque un robot necesita razonar sobre:

- espacios,
- rutas,
- sensores,
- acciones,
- objetos,
- mapas,
- incertidumbre,
- movimientos posibles,
- relaciones entre observaciones,
- restricciones entre poses.

Por ejemplo:

| Problema robótico | Uso de grafos |
|---|---|
| Navegación | Lugares conectados por caminos |
| Planificación de movimiento | Configuraciones conectadas por movimientos válidos |
| Planificación de tareas | Acciones conectadas por dependencias |
| Percepción | Objetos conectados por relaciones espaciales |
| SLAM | Poses conectadas por mediciones relativas |
| Multi-robot | Grafos de varios robots conectados por lugares comunes |

La idea más importante para esta hoja es que los grafos nos permitirán ir desde algo muy básico:

```text
A está conectado con B
```

hasta algo mucho más avanzado:

```text
La pose x_j debería cumplir una medición relativa respecto a la pose x_i,
con cierta incertidumbre, y el optimizador debe ajustar todo el grafo.
```

Esa evolución conceptual es la que llevará desde los fundamentos de grafos hasta Graph SLAM.

---

### 1.1.9. Relación con Graph SLAM

Aunque ahora estemos en un apartado introductorio, conviene adelantar la conexión con SLAM.

En Graph SLAM, un grafo puede representar la trayectoria de un robot.

```text
x1 --- x2 --- x3 --- x4 --- x5
```

Donde:

- `x1`, `x2`, `x3`, etc. son poses del robot.
- Las aristas son mediciones relativas.
- Un prior puede fijar el origen del mapa.
- Un loop closure añade una arista entre una pose actual y una pose antigua.
- El optimizador mueve los nodos para reducir el error total.

De forma intuitiva:

```text
Vértices = poses que quiero estimar
Aristas  = restricciones que quiero cumplir
Optimizar = mover las poses hasta que las restricciones encajen lo mejor posible
```

Por tanto, Graph SLAM no deja de ser una aplicación avanzada de una idea básica:

> Representar entidades y relaciones mediante un grafo.

---

### 1.1.10. Código previsto del apartado

El código de este apartado se encuentra en el repositorio:

- [`01_crear_grafo_basico.py`](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/01_fundamentos/01_crear_grafo_basico.py)

En este primer ejemplo, el objetivo del script no es resolver todavía ningún algoritmo de grafos. La idea es mostrar únicamente cómo se crea un grafo básico en Python usando `networkx`.

La parte importante del código es la función `crear_grafo_basico()`, donde se definen los nodos y las aristas:

```python
def crear_grafo_basico():
    """
    Crea un grafo básico no dirigido.

    En este ejemplo:
    - Los nodos representan lugares de una casa.
    - Las aristas representan conexiones entre esos lugares.
    """

    grafo = nx.Graph()

    grafo.add_nodes_from([
        "Entrada",
        "Pasillo",
        "Cocina",
        "Salón",
        "Habitación",
    ])

    grafo.add_edges_from([
        ("Entrada", "Pasillo"),
        ("Pasillo", "Cocina"),
        ("Pasillo", "Salón"),
        ("Salón", "Habitación"),
    ])

    return grafo
```

La instrucción:

```python
grafo = nx.Graph()
```

crea un grafo **no dirigido**. Esto significa que las conexiones no tienen sentido obligatorio. Si existe una conexión entre `Entrada` y `Pasillo`, se interpreta que también se puede ir de `Pasillo` a `Entrada`.

Después, con:

```python
grafo.add_nodes_from([...])
```

se añaden los vértices del grafo. En este caso, cada vértice representa un lugar de una casa.

Finalmente, con:

```python
grafo.add_edges_from([...])
```

se añaden las aristas. Cada arista representa una relación de conexión entre dos lugares.

Por ejemplo:

```python
("Entrada", "Pasillo")
```

significa que existe una conexión entre la entrada y el pasillo.

La idea principal de este código es ver que un grafo se puede construir de forma muy directa:

1. Se crea el grafo.
2. Se añaden los nodos.
3. Se añaden las aristas.
4. Se devuelve el grafo para poder visualizarlo o usarlo en algoritmos posteriores.

> **Idea clave:**  
> Crear un grafo consiste en definir qué entidades existen y qué relaciones hay entre ellas.

---

### 1.1.11. Resultado visual previsto

La imagen generada por el código se encuentra en el repositorio:

- [`01_crear_grafo_basico.png`](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/01_fundamentos/01_crear_grafo_basico.png)

![Grafo básico de lugares conectados de una casa](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/01_fundamentos/01_crear_grafo_basico.png)

En la imagen se observa un grafo sencillo donde cada nodo representa una zona de una casa:

- `Entrada`
- `Pasillo`
- `Cocina`
- `Salón`
- `Habitación`

Las aristas indican qué zonas están conectadas directamente entre sí. Por ejemplo, `Entrada` está conectada con `Pasillo`, y `Pasillo` actúa como una zona intermedia que conecta con `Cocina` y `Salón`.

Este ejemplo permite interpretar visualmente la idea básica de grafo:

```text
nodos   = lugares de la casa
aristas = conexiones entre lugares
```

Aunque el ejemplo es muy simple, la misma estructura puede ampliarse para representar problemas más complejos, como mapas topológicos de un robot móvil, redes de transporte, dependencias entre tareas o poses conectadas en un problema de SLAM.

> **Idea clave:**  
> El dibujo del grafo ayuda a visualizar las relaciones, pero lo importante es que esas relaciones ya están guardadas en una estructura matemática y computacional sobre la que luego podremos aplicar algoritmos.

---

### 1.1.12. Ideas importantes del apartado

- Un grafo representa entidades y relaciones.
- Las entidades se representan mediante nodos.
- Las relaciones se representan mediante aristas.
- Un grafo puede representar problemas muy distintos.
- La utilidad de un grafo está en que permite aplicar algoritmos.
- En robótica, los grafos sirven para navegación, planificación, percepción y SLAM.
- En Graph SLAM, los nodos suelen ser poses y las aristas suelen ser restricciones.

---

### 1.1.13. Errores comunes

| Error | Explicación |
|---|---|
| Pensar que un grafo es solo un dibujo | El dibujo es solo una representación visual. El grafo es una estructura matemática y computacional. |
| Creer que todos los grafos representan mapas | Los grafos pueden representar redes sociales, tareas, sensores, conocimiento, poses, landmarks y muchas otras cosas. |
| Confundir nodo con posición física | A veces un nodo es una posición, pero también puede ser una persona, tarea, objeto, estado o variable. |
| Confundir arista con camino físico | Una arista puede ser una carretera, pero también una dependencia, una medición, una relación semántica o una restricción. |
| Pensar que todas las aristas son iguales | Las aristas pueden tener dirección, peso, incertidumbre, coste o tipo de relación. |

---

### 1.1.14. Mini resumen

Un grafo es una forma de representar elementos conectados entre sí. Los elementos se llaman nodos y las conexiones se llaman aristas.

La potencia de los grafos está en que permiten transformar problemas reales en estructuras sobre las que se pueden aplicar algoritmos.

En robótica, esta idea aparece constantemente: un robot puede usar grafos para navegar, planificar movimientos, ordenar tareas, representar conocimiento, fusionar mapas o corregir su trayectoria mediante Graph SLAM.

---

### 1.1.15. Conexiones con otros apartados

| Apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](#1-2-elementos-basicos-de-un-grafo) | Profundiza en nodos, aristas, grados, vecinos y caminos. |
| [1.3. Tipos de grafos](#1-3-tipos-de-grafos) | Explica las variantes de grafos: dirigidos, ponderados, conexos, cíclicos, etc. |
| [2.1. Cómo representar un grafo en un ordenador](#2-1-como-representar-un-grafo-en-un-ordenador) | Muestra cómo guardar un grafo como estructura de datos. |
| [3. Algoritmos fundamentales en grafos](#3-algoritmos-fundamentales-en-grafos) | Explica los algoritmos que dan utilidad práctica a los grafos. |
| [4. Grafos aplicados a robótica](#4-grafos-aplicados-a-robotica) | Conecta los grafos con problemas robóticos reales. |
| [6. Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos) | Aplica los grafos a optimización de trayectorias y mapas. |

---

### 1.1.16. Posibles relaciones con otras disciplinas

| Disciplina / Wiki | Relación futura |
|---|---|
| [[ROS2]] | Los sistemas robóticos en ROS2 pueden representarse como grafos de nodos, topics, servicios y acciones. |
| [[Gazebo]] | Los entornos simulados pueden convertirse en grafos de navegación, sensores y modelos conectados. |
| [[OpenCV]] | La visión por computador usa grafos en matching, SLAM visual, reconstrucción y relaciones entre objetos. |
| [[Robot Manipulador]] | La planificación de movimiento puede representarse como grafos de configuraciones articulares. |
| [[TFG]] | El proyecto de dron puede conectar grafos, SLAM, navegación, ROS2, Gazebo y visión. |
| [[Métodos Matemáticos]] | Los grafos se apoyan en matrices, optimización, álgebra y estructuras discretas. |
| [[N8N]] | Los flujos de automatización pueden interpretarse como grafos dirigidos de acciones y dependencias. |
| [[ESP32]] | Redes de sensores, comunicación IoT y dispositivos conectados pueden modelarse mediante grafos. |

---

### 1.1.17. Siguiente lectura recomendada

Después de este apartado, lo más natural es continuar con:

1. [1.2. Elementos básicos de un grafo](#1-2-elementos-basicos-de-un-grafo)
2. [1.3. Tipos de grafos](#1-3-tipos-de-grafos)
3. [2.1. Cómo representar un grafo en un ordenador](#2-1-como-representar-un-grafo-en-un-ordenador)


<a id="1-2-elementos-basicos-de-un-grafo"></a>

## 1.2. Elementos básicos de un grafo

En el apartado anterior se introdujo la idea general de grafo como una forma de representar **entidades** y **relaciones**. En este apartado se estudian los elementos básicos que permiten leer, construir y analizar un grafo con precisión.

El objetivo no es todavía aplicar algoritmos complejos, sino aprender el vocabulario mínimo necesario para poder entender después BFS, DFS, Dijkstra, A*, árboles, mapas topológicos y Graph SLAM.

---

### Mapa del apartado

```mermaid
flowchart LR
    A[1. Fundamentos de grafos] --> B[1.2. Elementos básicos]

    B --> C[Nodos]
    B --> D[Aristas]
    B --> E[Adyacencia]
    B --> F[Grado]
    B --> G[Caminos]
    B --> H[Ciclos]
    B --> I[Componentes]
    B --> J[Ejemplo visual]

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-2-elementos-basicos-de-un-grafo" "Ir a 1.2. Elementos básicos de un grafo"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#124-vértices-o-nodos" "Ir a vértices o nodos"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#125-aristas" "Ir a aristas"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#126-adyacencia-vecindad-e-incidencia" "Ir a adyacencia, vecindad e incidencia"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#127-grado-de-un-nodo" "Ir a grado de un nodo"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#128-caminos-y-longitud-de-camino" "Ir a caminos"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#129-introducción-a-ciclos-componentes-y-conectividad" "Ir a ciclos, componentes y conectividad"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#129-introducción-a-ciclos-componentes-y-conectividad" "Ir a ciclos, componentes y conectividad"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1210-ejemplo-conceptual" "Ir al ejemplo conceptual"
```

---

### 1.2.1. Objetivo del apartado

En este apartado se pretende aprender a **leer un grafo**.

Leer un grafo significa ser capaz de responder preguntas como:

- ¿Cuáles son los nodos?
- ¿Cuáles son las aristas?
- ¿Qué nodos están conectados?
- ¿Cuántas conexiones tiene un nodo?
- ¿Existe un camino entre dos nodos?
- ¿Hay algún ciclo?
- ¿El grafo está conectado o tiene partes separadas?

Estas preguntas parecen sencillas, pero son la base de casi todos los algoritmos posteriores.

Por ejemplo, antes de aplicar Dijkstra o A*, hay que saber qué nodos existen y qué aristas los conectan. Antes de detectar comunidades, hay que conocer las conexiones. Antes de optimizar un grafo de SLAM, hay que saber qué variables hay y qué restricciones las relacionan.

> **Idea clave:**  
> Para poder aplicar algoritmos sobre un grafo, primero hay que entender sus elementos básicos.

---

### 1.2.2. Idea intuitiva

Un grafo puede verse como un conjunto de **cosas conectadas entre sí**.

Por ejemplo:

```text
A ---- B ---- C
      |
      D
```

En este dibujo:

- `A`, `B`, `C` y `D` son nodos.
- Las líneas son aristas.
- `B` está conectado con `A`, `C` y `D`.
- `A` no está conectado directamente con `C`, pero sí existe un camino de `A` a `C` pasando por `B`.

Aunque el dibujo sea simple, ya aparecen muchos conceptos importantes:

| Concepto | Ejemplo en el grafo |
|---|---|
| Nodo | `A`, `B`, `C`, `D` |
| Arista | `A-B`, `B-C`, `B-D` |
| Vecino de `B` | `A`, `C`, `D` |
| Grado de `B` | `3` |
| Camino de `A` a `C` | `A → B → C` |
| Nodo central | `B`, porque conecta varias partes |

Este tipo de lectura será muy importante en robótica. Si los nodos fueran habitaciones, `B` podría ser un pasillo central. Si los nodos fueran poses de un robot, `B` podría ser una pose intermedia. Si los nodos fueran tareas, `B` podría ser una acción necesaria antes de continuar.

---

### 1.2.3. Definición formal de un grafo

Formalmente, un grafo se suele escribir como:

```math
G = (V, E)
```

Donde:

- `G` es el grafo.
- `V` es el conjunto de vértices o nodos.
- `E` es el conjunto de aristas.

Por ejemplo:

```math
V = \{A, B, C, D\}
```

```math
E = \{(A,B), (B,C), (B,D)\}
```

Esto significa que el grafo tiene cuatro nodos y tres conexiones.

También puede escribirse de manera más cercana a programación:

```text
Nodos:
A, B, C, D

Aristas:
A -- B
B -- C
B -- D
```

La definición `G = (V, E)` es muy importante porque separa claramente dos ideas:

| Parte | Significado | Pregunta que responde |
|---|---|---|
| `V` | Qué elementos existen | ¿Qué cosas forman parte del sistema? |
| `E` | Qué relaciones existen | ¿Qué cosas están conectadas entre sí? |

En apartados posteriores, esta definición se ampliará para incluir pesos, direcciones, incertidumbre, restricciones y funciones de coste.

---

### 1.2.4. Vértices o nodos

Los **vértices** o **nodos** son los elementos básicos del grafo.

Un nodo puede representar muchas cosas distintas según el problema:

| Contexto | Qué puede representar un nodo |
|---|---|
| Red social | Una persona |
| Mapa de carreteras | Una ciudad o cruce |
| Web | Una página |
| Robótica móvil | Una posición o lugar |
| Robot manipulador | Una configuración articular |
| Planificación de tareas | Una acción o estado |
| Visión por computador | Un objeto, punto o característica |
| Graph SLAM | Una pose del robot o un landmark |

Por eso, un nodo no tiene un significado único. Su significado depende del modelo que se esté construyendo.

Por ejemplo, en un mapa topológico de una casa:

```text
Entrada, Pasillo, Cocina, Salón, Habitación
```

cada nodo representa un lugar.

En Pose Graph SLAM:

```text
x1, x2, x3, x4
```

cada nodo puede representar una pose del robot en un instante determinado.

En 2D, una pose puede escribirse como:

```math
x_i = [x, y, \theta]
```

donde:

- `x` es la posición horizontal.
- `y` es la posición vertical.
- `θ` es la orientación.

> **Idea clave:**  
> Un nodo es una variable, entidad, estado, lugar, objeto o concepto que queremos representar dentro del grafo.

---

### 1.2.5. Aristas

Las **aristas** son las conexiones entre nodos.

Si los nodos son entidades, las aristas representan relaciones entre esas entidades.

Ejemplo:

```text
A ---- B
```

Aquí existe una arista entre `A` y `B`.

Según el contexto, una arista puede representar cosas muy distintas:

| Contexto | Qué puede representar una arista |
|---|---|
| Red social | Amistad o seguimiento |
| Mapa de carreteras | Carretera entre dos ciudades |
| Navegación robótica | Camino transitable entre dos lugares |
| Planificación | Transición entre estados |
| Tareas | Dependencia entre acciones |
| Visión | Relación espacial entre objetos |
| Graph SLAM | Medición relativa entre poses |

Por ejemplo, en navegación robótica:

```text
Pasillo ---- Cocina
```

puede significar que el robot puede moverse desde el pasillo hasta la cocina.

En Pose Graph SLAM:

```text
x1 ---- x2
```

puede significar que hay una medición de odometría que relaciona la pose `x1` con la pose `x2`.

La diferencia es importante:

- En un grafo normal, una arista puede significar simplemente “hay conexión”.
- En un grafo de restricciones, una arista puede significar “estas dos variables deberían cumplir una relación medida”.

Esto será fundamental cuando se estudie Graph SLAM.

> **Idea clave:**  
> Una arista no es solo una línea: representa una relación, conexión, transición, coste, dependencia o medición entre nodos.

---

### 1.2.6. Adyacencia, vecindad e incidencia

Dos nodos son **adyacentes** si están conectados directamente por una arista.

Ejemplo:

```text
A ---- B ---- C
```

En este grafo:

- `A` y `B` son adyacentes.
- `B` y `C` son adyacentes.
- `A` y `C` no son adyacentes directamente.

Sin embargo, aunque `A` y `C` no sean adyacentes, sí están conectados mediante un camino:

```text
A → B → C
```

La **vecindad** de un nodo es el conjunto de nodos conectados directamente con él.

Por ejemplo:

```text
A ---- B ---- C
      |
      D
```

La vecindad de `B` es:

```math
N(B) = \{A, C, D\}
```

La vecindad de `A` es:

```math
N(A) = \{B\}
```

Una arista es **incidente** a un nodo si toca ese nodo.

En el mismo ejemplo, las aristas incidentes a `B` son:

```text
A-B
B-C
B-D
```

Estos conceptos permiten describir localmente cómo se conecta un nodo con su entorno.

| Concepto | Significado |
|---|---|
| Adyacencia | Dos nodos están conectados directamente |
| Vecindad | Conjunto de vecinos directos de un nodo |
| Incidencia | Relación entre una arista y el nodo que toca |

> **Aplicación en robótica:**  
> En un mapa topológico, la vecindad de un nodo indica a qué lugares puede moverse el robot directamente desde su posición actual.

---

### 1.2.7. Grado de un nodo

El **grado** de un nodo es el número de aristas que inciden sobre él.

En un grafo no dirigido, el grado indica cuántos vecinos directos tiene un nodo.

Ejemplo:

```text
A ---- B ---- C
      |
      D
```

El nodo `B` tiene tres conexiones:

```text
B-A
B-C
B-D
```

Por tanto:

```math
grado(B) = 3
```

El nodo `A` solo tiene una conexión:

```math
grado(A) = 1
```

El grado puede dar información importante sobre el papel de un nodo dentro del grafo.

| Tipo de nodo | Interpretación |
|---|---|
| Grado 0 | Nodo aislado |
| Grado 1 | Nodo hoja o extremo |
| Grado alto | Nodo muy conectado |
| Grado muy alto | Posible nodo central o crítico |

En un mapa de habitaciones, un nodo con grado alto podría ser un pasillo principal. En una red de comunicaciones, podría ser un router importante. En un grafo social, podría ser una persona muy conectada.

En grafos dirigidos aparecen dos conceptos adicionales:

| Concepto | Significado |
|---|---|
| Grado de entrada | Número de aristas que llegan al nodo |
| Grado de salida | Número de aristas que salen del nodo |

Ejemplo:

```text
A ---> B ---> C
      ↑
      D
```

Para el nodo `B`:

- Entran aristas desde `A` y `D`.
- Sale una arista hacia `C`.

Por tanto:

```math
grado\_entrada(B) = 2
```

```math
grado\_salida(B) = 1
```

> **Idea clave:**  
> El grado de un nodo mide cuántas conexiones directas tiene. Es una de las primeras formas de medir la importancia local de un nodo.

---

### 1.2.8. Caminos y longitud de camino

Un **camino** es una secuencia de nodos conectados mediante aristas.

Ejemplo:

```text
A ---- B ---- C ---- D
```

Un camino desde `A` hasta `D` es:

```text
A → B → C → D
```

La **longitud del camino** puede medirse de varias formas.

En un grafo no ponderado, normalmente se mide por el número de aristas recorridas.

En el ejemplo anterior:

```text
A → B → C → D
```

tiene longitud `3`, porque usa tres aristas:

```text
A-B
B-C
C-D
```

En un grafo ponderado, la longitud puede ser la suma de los pesos.

Ejemplo:

```text
A --2-- B --5-- C --1-- D
```

La longitud del camino `A → B → C → D` sería:

```math
2 + 5 + 1 = 8
```

Esto es muy importante en navegación robótica. Un robot no solo quiere saber si puede llegar a un lugar, sino cuánto cuesta llegar.

El coste puede representar:

- distancia,
- tiempo,
- energía,
- riesgo,
- cercanía a obstáculos,
- dificultad del terreno,
- incertidumbre,
- penalización de una zona.

Por eso, los caminos son la base de algoritmos como BFS, Dijkstra y A*.

> **Idea clave:**  
> Un camino indica una forma de llegar de un nodo a otro siguiendo aristas. Si las aristas tienen pesos, el camino tiene un coste acumulado.

---

### 1.2.9. Introducción a ciclos, componentes y conectividad

Aunque estos conceptos se estudiarán con más detalle en el apartado `1.4`, conviene introducirlos aquí porque forman parte del vocabulario básico.

#### Ciclo

Un **ciclo** aparece cuando se puede salir de un nodo y volver a él siguiendo aristas sin repetir exactamente el mismo recorrido de ida y vuelta.

Ejemplo:

```text
A ---- B
|      |
D ---- C
```

Aquí existe un ciclo:

```text
A → B → C → D → A
```

Los ciclos son importantes porque pueden representar rutas alternativas, redundancia o bucles.

En SLAM, una idea relacionada es el **loop closure**, cuando el robot reconoce un lugar ya visitado y añade una restricción entre una pose actual y una pose antigua.

#### Componente conexa

Una **componente conexa** es un grupo de nodos conectados entre sí.

Ejemplo:

```text
A ---- B ---- C      D ---- E
```

Aquí hay dos componentes:

```text
Componente 1: A, B, C
Componente 2: D, E
```

No existe ningún camino entre `A` y `D`, porque pertenecen a componentes distintas.

#### Conectividad

Un grafo es **conexo** si existe un camino entre cualquier par de nodos.

El grafo:

```text
A ---- B ---- C
```

es conexo.

El grafo:

```text
A ---- B      C ---- D
```

no es conexo.

> **Aplicación en robótica:**  
> Si un mapa topológico no es conexo, significa que hay zonas a las que el robot no puede llegar desde su posición actual.

---

### 1.2.10. Ejemplo conceptual

Supongamos el siguiente grafo de una casa:

```text
Entrada ---- Pasillo ---- Cocina
               |
             Salón ---- Habitación
```

Podemos interpretarlo así:

| Elemento | Interpretación |
|---|---|
| `Entrada` | Lugar de acceso a la casa |
| `Pasillo` | Zona central de conexión |
| `Cocina` | Habitación conectada al pasillo |
| `Salón` | Zona conectada al pasillo y a la habitación |
| `Habitación` | Lugar accesible desde el salón |

Las aristas serían:

```text
Entrada -- Pasillo
Pasillo -- Cocina
Pasillo -- Salón
Salón -- Habitación
```

Ahora podemos hacer preguntas sobre el grafo:

| Pregunta | Respuesta |
|---|---|
| ¿Cuál es el grado de `Pasillo`? | `3` |
| ¿Cuáles son los vecinos de `Salón`? | `Pasillo`, `Habitación` |
| ¿Existe camino de `Entrada` a `Cocina`? | Sí: `Entrada → Pasillo → Cocina` |
| ¿Existe camino de `Cocina` a `Habitación`? | Sí: `Cocina → Pasillo → Salón → Habitación` |
| ¿Qué nodo parece más central? | `Pasillo` |

Esta lectura es muy parecida a lo que haría un robot al usar un mapa topológico.

Si el robot está en `Entrada` y quiere ir a `Habitación`, necesita encontrar un camino válido:

```text
Entrada → Pasillo → Salón → Habitación
```

Más adelante, si cada arista tiene un coste, el robot podrá calcular no solo un camino posible, sino el mejor camino según una métrica.

---

### 1.2.11. Código del apartado

El código asociado a este apartado está en el siguiente archivo del repositorio:

- Ver [`02_elementos_basicos_grafo.py`](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/01_fundamentos/02_elementos_basicos_grafo.py)

En este apartado solo nos interesa el script que **crea el grafo** y **calcula sus datos básicos**. La parte de visualización se realiza mediante una clase auxiliar reutilizable, pero no se analiza aquí para mantener el foco en los conceptos del apartado.

El ejemplo usa un grafo mixto didáctico. Como `NetworkX` no tiene un tipo específico de grafo mixto con aristas dirigidas y no dirigidas en el mismo objeto, se usa `nx.MultiDiGraph()` y se añade a cada arista un atributo propio llamado `directed`.

```python
def crear_grafo_elementos_basicos():
    """
    Crea un grafo mixto para estudiar los elementos básicos de un grafo.

    En este ejemplo:
    - Los nodos representan lugares de una casa.
    - Algunas aristas son no dirigidas, como conexiones físicas entre habitaciones.
    - Algunas aristas son dirigidas, como relaciones con sentido concreto.
    - Todas las aristas tienen un peso asociado.

    Importante:
    NetworkX no tiene un tipo de grafo mixto directo.
    Por eso usamos nx.MultiDiGraph y añadimos un atributo "directed" a cada arista.
    """

    grafo = nx.MultiDiGraph()

    grafo.add_nodes_from([
        "Entrada",
        "Pasillo",
        "Cocina",
        "Salón",
        "Habitación",
        "Terraza",
    ])

    # Aristas no dirigidas.
    # Representan conexiones físicas que pueden recorrerse en ambos sentidos.
    grafo.add_edge(
        "Entrada",
        "Pasillo",
        directed=False,
        weight=2,
    )

    grafo.add_edge(
        "Pasillo",
        "Salón",
        directed=False,
        weight=3,
    )

    grafo.add_edge(
        "Salón",
        "Habitación",
        directed=False,
        weight=4,
    )

    # Aristas dirigidas.
    # Representan relaciones con sentido.
    grafo.add_edge(
        "Pasillo",
        "Cocina",
        directed=True,
        weight=5,
    )

    grafo.add_edge(
        "Cocina",
        "Terraza",
        directed=True,
        weight=1,
    )

    grafo.add_edge(
        "Terraza",
        "Salón",
        directed=True,
        weight=6,
    )

    return grafo
```

La función anterior crea los vértices y las aristas del grafo. Cada vértice representa un lugar y cada arista representa una relación entre dos lugares.

En este ejemplo hay dos tipos de aristas:

| Tipo de arista | Ejemplo | Interpretación |
|---|---|---|
| No dirigida | `Entrada -- Pasillo` | Se puede entender como una conexión física en ambos sentidos. |
| Dirigida | `Pasillo → Cocina` | La relación tiene un sentido concreto. |

Además, cada arista tiene un peso mediante el atributo `weight`. En este ejemplo el peso puede interpretarse como coste, distancia, dificultad o cualquier valor numérico asociado a la relación.

Después de crear el grafo, se calcula información importante sobre sus vértices y aristas:

```python
def calcular_datos_importantes(grafo):
    """
    Calcula información básica de los vértices y aristas del grafo.

    Para cada vértice calcula:
    - vecinos,
    - grado total,
    - grado de entrada,
    - grado de salida.

    Criterio usado:
    - El grado total cuenta todas las aristas incidentes.
    - El grado de entrada solo cuenta aristas dirigidas que llegan al nodo.
    - El grado de salida solo cuenta aristas dirigidas que salen del nodo.
    - Las aristas no dirigidas cuentan para el grado total, pero no para
      el grado de entrada ni para el grado de salida.
    """

    datos_vertices = {}

    for nodo in grafo.nodes():
        datos_vertices[nodo] = {
            "vecinos": set(),
            "grado_total": 0,
            "grado_entrada": 0,
            "grado_salida": 0,
        }

    datos_aristas = {}

    for origen, destino, key, datos in grafo.edges(keys=True, data=True):
        directed = datos.get("directed", True)
        weight = datos.get("weight", None)

        # Toda arista conecta ambos nodos a nivel de vecindad general.
        datos_vertices[origen]["vecinos"].add(destino)
        datos_vertices[destino]["vecinos"].add(origen)

        # Toda arista cuenta como incidente para ambos nodos.
        datos_vertices[origen]["grado_total"] += 1
        datos_vertices[destino]["grado_total"] += 1

        if directed:
            datos_vertices[origen]["grado_salida"] += 1
            datos_vertices[destino]["grado_entrada"] += 1

        datos_aristas[(origen, destino, key)] = {
            "origen": origen,
            "destino": destino,
            "dirigida": directed,
            "peso": weight,
        }

    # Convertimos los conjuntos de vecinos en listas ordenadas para que
    # sean más fáciles de imprimir y mostrar.
    for nodo in datos_vertices:
        datos_vertices[nodo]["vecinos"] = sorted(datos_vertices[nodo]["vecinos"])

    return {
        "vertices": datos_vertices,
        "aristas": datos_aristas,
    }
```

Esta función recorre todas las aristas del grafo y calcula los datos principales de cada vértice.

El criterio usado es importante:

| Concepto | Cómo se calcula en este ejemplo |
|---|---|
| Vecinos | Todos los nodos conectados por alguna arista. |
| Grado total | Número total de aristas incidentes al vértice. |
| Grado de entrada | Número de aristas dirigidas que llegan al vértice. |
| Grado de salida | Número de aristas dirigidas que salen del vértice. |
| Peso | Valor numérico asociado a una arista. |

> **Idea clave:**  
> El código convierte las definiciones teóricas del apartado en datos calculables. Un vértice deja de ser solo un punto dibujado y pasa a tener propiedades como vecinos, grado total, grado de entrada y grado de salida.

---

### 1.2.12. Resultado visual

La ejecución del script genera una imagen del grafo y la guarda en el repositorio:

![Grafo con vértices, aristas, pesos y direcciones](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/01_fundamentos/02_elementos_basicos_grafo.png)

En la imagen se observa un grafo formado por lugares de una casa: `Entrada`, `Pasillo`, `Cocina`, `Salón`, `Habitación` y `Terraza`.

Las aristas representan relaciones entre esos lugares. Algunas aparecen como líneas sin flecha, indicando relaciones no dirigidas, y otras aparecen con flecha, indicando relaciones dirigidas. Sobre cada arista aparece su peso mediante una etiqueta del tipo `w=2`, `w=3`, `w=5`, etc.

Este resultado visual permite identificar rápidamente varios elementos básicos:

- los **vértices**, representados como nodos con nombre;
- las **aristas**, representadas como conexiones entre nodos;
- la **dirección** de algunas aristas, representada mediante flechas;
- el **peso** de cada arista, mostrado sobre la conexión;
- la **vecindad** entre nodos, observando qué vértices están conectados.

> **Idea clave:**  
> El grafo dibujado es una representación visual de una estructura matemática. Lo importante no es solo la imagen, sino que el programa puede calcular propiedades del grafo a partir de sus vértices y aristas.

---

### 1.2.13. Vídeo demostrativo

El vídeo de demostración está guardado en el repositorio: [Ver vídeo en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/01_fundamentos/02_elementos_basicos_grafo.webm).

[02_elementos_basicos_grafo.webm](https://github.com/user-attachments/assets/eed9bf64-9afb-4a58-9801-f8146c2ef9ad)

En el vídeo se muestra la ejecución del script. Primero aparece la información calculada por terminal, donde se listan los datos de los vértices y de las aristas.

La salida de terminal permite comprobar que el programa ha calculado correctamente:

- los vecinos de cada vértice;
- el grado total;
- el grado de entrada;
- el grado de salida;
- el tipo de cada arista;
- el peso asociado a cada arista.

Ejemplo de la información que aparece por terminal:

```text
=== Información de vértices ===

Vértice: Terraza
  Vecinos: Cocina, Salón
  Grado total: 2
  Grado de entrada: 1
  Grado de salida: 1

=== Información de aristas ===
  Entrada -> Pasillo | tipo: no dirigida | peso: 2
  Pasillo -> Salón | tipo: no dirigida | peso: 3
  Pasillo -> Cocina | tipo: dirigida | peso: 5
  Cocina -> Terraza | tipo: dirigida | peso: 1
  Salón -> Habitación | tipo: no dirigida | peso: 4
  Terraza -> Salón | tipo: dirigida | peso: 6
```

Después se muestra la ventana visual del grafo. Al pasar el ratón por encima de un vértice, aparece una pequeña caja de información con sus datos principales: vecinos, grado total, grado de entrada y grado de salida.

Al pasar el ratón por encima de una arista, aparece información sobre esa conexión: si es dirigida o no dirigida, cuál es su origen, cuál es su destino y cuál es su peso.

> **Idea clave:**  
> El vídeo conecta la parte computacional con la parte visual: la terminal muestra los valores calculados y la ventana del grafo permite entender esos valores de forma intuitiva.

### 1.2.14. Errores comunes

| Error | Explicación |
|---|---|
| Pensar que un nodo siempre representa un lugar físico | Un nodo puede representar una persona, una pose, una tarea, un objeto, un estado o una variable. |
| Pensar que una arista siempre representa una distancia | Una arista puede representar cualquier relación: conexión, transición, dependencia, coste o medición. |
| Confundir adyacencia con conectividad | Dos nodos son adyacentes si están conectados directamente. Pueden estar conectados mediante un camino sin ser adyacentes. |
| Confundir grado con distancia | El grado cuenta conexiones directas de un nodo. La distancia o longitud de camino mide cómo llegar de un nodo a otro. |
| Pensar que todos los grafos están conectados | Un grafo puede tener varias componentes separadas. |
| Pensar que el dibujo determina el grafo | La posición visual de los nodos no importa tanto como las conexiones reales entre ellos. |

---

### 1.2.15. Resumen rápido

- Un grafo se define como `G = (V, E)`.
- `V` es el conjunto de vértices o nodos.
- `E` es el conjunto de aristas.
- Los nodos representan entidades, variables, estados, poses, lugares u objetos.
- Las aristas representan relaciones, conexiones, transiciones, restricciones o mediciones.
- Dos nodos son adyacentes si están unidos directamente por una arista.
- La vecindad de un nodo es el conjunto de nodos conectados directamente a él.
- El grado de un nodo es el número de conexiones directas que tiene.
- Un camino es una secuencia de nodos conectados por aristas.
- Una componente conexa es un grupo de nodos conectados entre sí.
- Estos conceptos son la base para algoritmos como BFS, DFS, Dijkstra, A* y Graph SLAM.

---

### 1.2.16. Conexiones con otras páginas

| Página / Wiki | Relación |
|---|---|
| [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-1-que-es-un-grafo-y-por-que-es-util) | Introduce la idea general de grafo como entidades y relaciones. |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos) | Usa estos elementos básicos para clasificar grafos dirigidos, ponderados, cíclicos, etc. |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles) | Profundiza en caminos, ciclos, conectividad y árboles. |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador) | Explica cómo guardar nodos y aristas en estructuras de datos. |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs) | Usa vecinos y adyacencia para explorar el grafo por niveles. |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs) | Usa caminos y adyacencia para explorar ramas en profundidad. |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-2-pose-graph-slam) | Usa nodos como poses y aristas como mediciones relativas. |

---

### 1.2.17. Posibles relaciones con otras disciplinas

| Disciplina | Relación con este apartado |
|---|---|
| ROS2 | Los nodos de ROS2 no son nodos de un grafo matemático, pero el sistema completo de comunicaciones puede representarse como un grafo de nodos y topics. |
| Gazebo | Un entorno simulado puede convertirse en un grafo de zonas transitables, sensores, modelos o frames. |
| OpenCV / Visión por computador | Los objetos, características o correspondencias entre imágenes pueden modelarse como nodos y relaciones. |
| Robot Manipulador | Las configuraciones articulares pueden verse como nodos y los movimientos válidos como aristas. |
| TFG / Dron | Las poses del dron, mediciones de sensores y mapas pueden representarse mediante grafos. |
| Métodos Matemáticos | Los conceptos de nodo, arista, grado y camino son la base para aplicar álgebra, matrices, optimización y teoría de grafos. |
| SLAM | Las poses y landmarks se modelan como vértices, mientras que la odometría y observaciones se modelan como aristas o factores. |

---

### 1.2.18. Siguiente lectura recomendada

Después de entender los elementos básicos de un grafo, el siguiente paso natural es estudiar los tipos de grafos.

Lecturas recomendadas:

1. [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-3-tipos-de-grafos)
2. [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
3. [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador)


<a id="1-3-tipos-de-grafos"></a>

## 1.3. Tipos de grafos

En los apartados anteriores se explicó qué es un grafo y cuáles son sus elementos básicos: vértices, aristas, vecinos, grados y caminos. Ahora vamos a clasificar los grafos según las propiedades de sus aristas y de su estructura.

Esta clasificación es importante porque **no todos los grafos se analizan igual**. Un algoritmo que funciona sobre un grafo sin pesos puede no ser adecuado para un grafo ponderado. Un grafo dirigido representa relaciones distintas a un grafo no dirigido. Un grafo con ciclos permite comportamientos que un grafo acíclico no permite.

En robótica, esta diferencia es fundamental. Un mapa de habitaciones puede representarse como un grafo no dirigido, una secuencia de tareas como un grafo dirigido, una red de caminos con distancias como un grafo ponderado y un problema de Graph SLAM como un grafo de restricciones.

---

### Mapa del apartado

```mermaid
flowchart LR
    A[1. Fundamentos de grafos] --> B[1.3. Tipos de grafos]

    B --> C[No dirigidos]
    B --> D[Dirigidos]
    B --> E[No ponderados]
    B --> F[Ponderados]
    B --> G[Conexos]
    B --> H[No conexos]
    B --> I[Cíclicos]
    B --> J[Acíclicos]
    B --> K[Resumen comparativo]
    B --> L[Ejemplo visual]

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos" "Ir a 1.3. Tipos de grafos"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#134-grafos-no-dirigidos" "Ir a grafos no dirigidos"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#135-grafos-dirigidos" "Ir a grafos dirigidos"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#136-grafos-no-ponderados" "Ir a grafos no ponderados"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#137-grafos-ponderados" "Ir a grafos ponderados"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#138-grafos-conexos" "Ir a grafos conexos"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#139-grafos-no-conexos" "Ir a grafos no conexos"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1310-grafos-cíclicos" "Ir a grafos cíclicos"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1311-grafos-acíclicos" "Ir a grafos acíclicos"
    click K "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1312-comparativa-rápida-de-tipos-de-grafos" "Ir a la comparativa"
    click L "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1315-resultado-visual-del-apartado" "Ir al resultado visual"
```

---

### 1.3.1. Objetivo del apartado

El objetivo de este apartado es aprender a identificar los principales tipos de grafos y entender qué significa cada uno.

En concreto, se estudiarán los siguientes tipos:

- grafos no dirigidos,
- grafos dirigidos,
- grafos no ponderados,
- grafos ponderados,
- grafos conexos,
- grafos no conexos,
- grafos cíclicos,
- grafos acíclicos.

La idea no es memorizar nombres, sino entender qué cambia en el problema cuando cambia el tipo de grafo.

Por ejemplo:

- Si un grafo tiene pesos, podemos hablar de coste, distancia o tiempo.
- Si un grafo tiene dirección, no siempre se puede volver por donde se ha venido.
- Si un grafo no es conexo, puede haber zonas imposibles de alcanzar.
- Si un grafo tiene ciclos, puede haber bucles, rutas alternativas o cierres de trayectoria.
- Si un grafo es acíclico, puede representar dependencias ordenadas.

> **Idea clave:**  
> El tipo de grafo determina qué preguntas podemos hacer y qué algoritmos podemos aplicar.

---

### 1.3.2. Idea intuitiva

Un mismo conjunto de nodos puede representar problemas muy distintos dependiendo de cómo sean sus aristas.

Supongamos que tenemos tres lugares:

```text
A, B, C
```

Si los conectamos así:

```text
A ---- B ---- C
```

podemos interpretarlo como caminos de doble sentido.

Pero si los conectamos así:

```text
A ---> B ---> C
```

entonces aparece una dirección: se puede avanzar de `A` a `B` y de `B` a `C`, pero no necesariamente volver.

Si añadimos pesos:

```text
A --2-- B --5-- C
```

ahora las aristas tienen coste. No solo importa si existe conexión, sino cuánto cuesta usarla.

Y si cerramos el camino:

```text
A ---- B
 \    /
   C
```

aparece un ciclo.

Estos pequeños cambios modifican completamente el análisis del grafo.

---

### 1.3.3. Criterios principales de clasificación

Los grafos se pueden clasificar de muchas maneras, pero en esta introducción nos centraremos en cuatro criterios principales.

| Criterio | Pregunta que responde | Tipos principales |
|---|---|---|
| Dirección | ¿Las aristas tienen sentido? | Dirigido / no dirigido |
| Peso | ¿Las aristas tienen coste? | Ponderado / no ponderado |
| Conectividad | ¿Todos los nodos están comunicados? | Conexo / no conexo |
| Ciclos | ¿Se puede volver al punto inicial siguiendo aristas? | Cíclico / acíclico |

Estos criterios pueden combinarse.

Por ejemplo, un grafo puede ser:

- dirigido y ponderado,
- no dirigido y conexo,
- dirigido, ponderado y acíclico,
- no dirigido, no ponderado y con ciclos.

Por tanto, cuando se describe un grafo conviene indicar varias propiedades, no solo una.

---

### 1.3.4. Grafos no dirigidos

Un **grafo no dirigido** es un grafo cuyas aristas no tienen orientación.

Si existe una arista entre `A` y `B`, la relación se entiende en ambos sentidos:

```text
A ---- B
```

Esto significa que `A` está conectado con `B` y `B` está conectado con `A`.

Formalmente, una arista no dirigida puede escribirse como:

```math
\{A, B\}
```

o simplemente:

```math
(A, B)
```

cuando el contexto deja claro que no hay dirección.

Ejemplos reales de grafos no dirigidos:

| Contexto | Nodo | Arista no dirigida |
|---|---|---|
| Red social | Persona | Amistad mutua |
| Mapa de habitaciones | Habitación | Paso entre dos habitaciones |
| Red de carreteras | Ciudad | Carretera de doble sentido |
| Robot móvil | Lugar | Camino transitable en ambos sentidos |
| Electrónica | Componente o punto | Conexión física bidireccional |

En robótica móvil, un mapa topológico simple suele poder modelarse como un grafo no dirigido si el robot puede moverse en ambos sentidos entre dos lugares.

Ejemplo:

```text
Entrada ---- Pasillo ---- Cocina
              |
            Salón
```

Aquí, si el robot puede ir de `Entrada` a `Pasillo`, también puede volver de `Pasillo` a `Entrada`.

> **Idea clave:**  
> En un grafo no dirigido, la relación entre dos nodos es simétrica.

---

### 1.3.5. Grafos dirigidos

Un **grafo dirigido** es un grafo cuyas aristas tienen orientación.

Una arista dirigida se representa con una flecha:

```text
A ---> B
```

Esto significa que existe una conexión de `A` hacia `B`, pero no necesariamente de `B` hacia `A`.

Formalmente, una arista dirigida suele escribirse como un par ordenado:

```math
(A, B)
```

En este caso, el orden importa:

```math
(A, B) \neq (B, A)
```

Ejemplos reales de grafos dirigidos:

| Contexto | Nodo | Arista dirigida |
|---|---|---|
| Web | Página | Enlace hacia otra página |
| Tareas | Acción | Dependencia temporal |
| Robótica | Estado | Transición hacia otro estado |
| Automatización | Evento | Activación de una acción |
| Planificación | Subtarea | Debe ejecutarse antes que otra |

Ejemplo de planificación:

```text
Detectar objeto ---> Acercarse ---> Agarrar ---> Transportar ---> Soltar
```

Aquí no tendría sentido invertir cualquier flecha. El robot no puede soltar el objeto antes de agarrarlo.

En un grafo dirigido aparecen dos conceptos importantes:

| Concepto | Significado |
|---|---|
| Grado de entrada | Número de aristas que llegan a un nodo |
| Grado de salida | Número de aristas que salen de un nodo |

Por ejemplo:

```text
A ---> B ---> C
```

El nodo `B` tiene:

- grado de entrada `1`, porque recibe una arista desde `A`,
- grado de salida `1`, porque envía una arista hacia `C`.

> **Idea clave:**  
> En un grafo dirigido, las relaciones tienen sentido y no siempre se pueden recorrer al revés.

---

### 1.3.6. Grafos no ponderados

Un **grafo no ponderado** es un grafo cuyas aristas no tienen un valor numérico asociado.

En este tipo de grafo solo importa si existe o no existe una conexión.

Ejemplo:

```text
A ---- B ---- C
```

La arista entre `A` y `B` no tiene coste explícito. Se considera simplemente que `A` está conectado con `B`.

Este modelo es útil cuando todas las conexiones se consideran equivalentes.

Ejemplos:

| Contexto | Interpretación de una arista no ponderada |
|---|---|
| Red social simple | Dos personas están conectadas |
| Grafo de dependencias | Una tarea depende de otra |
| Mapa conceptual | Dos conceptos están relacionados |
| Grafo de estados | Una transición es posible |
| Exploración básica | Una celda es alcanzable desde otra |

En grafos no ponderados, el coste de un camino suele medirse por el número de aristas.

Por ejemplo:

```text
A ---- B ---- C ---- D
```

El camino de `A` a `D` tiene longitud `3`, porque atraviesa tres aristas.

Esto es precisamente lo que aprovecha BFS: en un grafo no ponderado, BFS encuentra caminos con el menor número de pasos.

> **Idea clave:**  
> En un grafo no ponderado, todas las aristas se tratan como si costaran lo mismo.

---

### 1.3.7. Grafos ponderados

Un **grafo ponderado** es un grafo en el que cada arista tiene un valor asociado, llamado normalmente **peso**.

Ejemplo:

```text
A --2-- B --5-- C
```

Aquí la arista `A-B` tiene peso `2`, mientras que la arista `B-C` tiene peso `5`.

El peso puede representar muchas cosas:

| Contexto | Qué puede representar el peso |
|---|---|
| Mapa de carreteras | Distancia |
| Navegación robótica | Coste de moverse |
| Robot móvil | Tiempo estimado |
| Dron | Energía consumida |
| Red de comunicación | Latencia |
| Sensor | Incertidumbre o confianza |
| SLAM | Peso de una restricción |

En robótica, los pesos son especialmente importantes porque no todos los caminos son igual de buenos.

Por ejemplo, un robot puede tener dos rutas posibles hacia una habitación:

```text
Ruta A: corta pero estrecha
Ruta B: más larga pero segura
```

El peso de una arista puede incluir distancia, riesgo, tiempo, energía o proximidad a obstáculos.

Esto permite resolver problemas de navegación más realistas.

En Graph SLAM, el peso de una arista suele estar relacionado con la confianza de una medición. Una medición fiable tiene más peso y una medición incierta tiene menos peso.

> **Idea clave:**  
> En un grafo ponderado, no solo importa si dos nodos están conectados, sino cuánto cuesta o cuánto pesa esa conexión.

---

### 1.3.8. Grafos conexos

Un **grafo conexo** es un grafo en el que existe al menos un camino entre cualquier par de nodos.

Ejemplo:

```text
A ---- B ---- C
      |
      D
```

En este grafo se puede llegar desde cualquier nodo a cualquier otro.

Por ejemplo:

- de `A` a `C`: `A → B → C`,
- de `D` a `A`: `D → B → A`,
- de `C` a `D`: `C → B → D`.

La conectividad es muy importante en navegación.

Si un mapa topológico es conexo, significa que el robot puede llegar de cualquier zona representada a cualquier otra zona, al menos desde el punto de vista del grafo.

En un almacén robotizado, por ejemplo, un grafo conexo indicaría que todos los pasillos, estanterías y zonas de carga están comunicados.

> **Idea clave:**  
> Un grafo conexo no tiene partes aisladas.

---

### 1.3.9. Grafos no conexos

Un **grafo no conexo** es un grafo que tiene al menos dos partes separadas sin camino entre ellas.

Ejemplo:

```text
A ---- B       C ---- D
```

Aquí existen dos grupos:

```text
{A, B}
```

```text
{C, D}
```

No existe ningún camino que permita ir de `A` a `C`.

A cada una de estas partes se le llama **componente conexa**.

En robótica, un grafo no conexo puede significar varias cosas:

| Situación | Interpretación |
|---|---|
| Mapa incompleto | El robot todavía no ha descubierto una conexión |
| Obstáculo bloqueando paso | Dos zonas han quedado separadas |
| Multi-robot SLAM | Cada robot tiene inicialmente su propio grafo |
| Error de percepción | Falta una arista que debería existir |
| Zonas inaccesibles | Hay áreas que el robot no puede alcanzar |

En SLAM multi-robot, es normal empezar con varios grafos no conectados. Cuando dos robots reconocen el mismo lugar, se añade una restricción entre ambos grafos y pueden pasar a formar un grafo conjunto.

> **Idea clave:**  
> Un grafo no conexo tiene varias partes separadas, llamadas componentes conexas.

---

### 1.3.10. Grafos cíclicos

Un **grafo cíclico** es un grafo que contiene al menos un ciclo.

Un ciclo es un camino que empieza y termina en el mismo nodo sin repetir aristas innecesariamente.

Ejemplo:

```text
A ---- B
|      |
D ---- C
```

En este grafo existe el ciclo:

```text
A → B → C → D → A
```

Los ciclos pueden tener muchas interpretaciones.

| Contexto | Qué puede representar un ciclo |
|---|---|
| Red de transporte | Ruta circular |
| Navegación | Posibilidad de volver al punto inicial |
| Programación | Dependencia circular |
| Robótica móvil | Recorrido que vuelve a un lugar anterior |
| SLAM | Cierre de bucle o loop closure |

En robótica, los ciclos son especialmente interesantes porque pueden indicar que existe una ruta alternativa.

Por ejemplo, si un robot puede ir de una habitación a otra por dos caminos distintos, el grafo puede contener ciclos.

En Graph SLAM, un ciclo en el grafo de poses puede aparecer cuando el robot vuelve a observar una zona ya visitada. Esto es la base del concepto de **loop closure**, que permite corregir la deriva acumulada.

> **Idea clave:**  
> Un ciclo permite salir de un nodo y volver a él siguiendo una secuencia de aristas.

---

### 1.3.11. Grafos acíclicos

Un **grafo acíclico** es un grafo que no contiene ciclos.

Ejemplo:

```text
A ---- B ---- C
      |
      D
```

Este grafo no tiene ningún camino cerrado que vuelva al punto inicial.

Un caso especialmente importante es el **grafo dirigido acíclico**, conocido como **DAG**:

```text
DAG = Directed Acyclic Graph
```

Los DAGs son muy útiles para representar dependencias.

Ejemplo:

```text
Comprar piezas ---> Montar robot ---> Cablear ---> Probar
```

Aquí no hay ciclos porque las tareas tienen un orden lógico. No se puede volver desde `Probar` a `Comprar piezas` como parte de la dependencia.

Si apareciera un ciclo como este:

```text
A depende de B
B depende de C
C depende de A
```

habría una contradicción: ninguna tarea podría empezar sin que otra anterior se hubiera completado.

En robótica, los grafos acíclicos aparecen en planificación de tareas, secuencias de montaje, pipelines de procesamiento y dependencias de ejecución.

> **Idea clave:**  
> Un grafo acíclico no permite volver al punto inicial mediante una secuencia cerrada de aristas.

---

### 1.3.12. Comparativa rápida de tipos de grafos

La siguiente tabla resume las diferencias principales entre los tipos de grafos estudiados.

| Tipo de grafo | Qué significa | Ejemplo de uso |
|---|---|---|
| No dirigido | Las aristas no tienen sentido | Habitaciones conectadas por puertas |
| Dirigido | Las aristas tienen sentido | Tareas que deben ejecutarse en orden |
| No ponderado | Todas las aristas valen igual | Exploración básica con BFS |
| Ponderado | Las aristas tienen coste o peso | Rutas con distancia, tiempo o riesgo |
| Conexo | Todos los nodos están comunicados | Mapa totalmente navegable |
| No conexo | Hay partes separadas | Mapas separados o zonas inaccesibles |
| Cíclico | Existe al menos un ciclo | Rutas alternativas o loop closure |
| Acíclico | No existen ciclos | Dependencias o planes de tareas |

También es importante recordar que estas propiedades se pueden combinar.

Por ejemplo:

```text
Un grafo de navegación puede ser no dirigido, ponderado, conexo y cíclico.
```

Mientras que:

```text
Un grafo de tareas puede ser dirigido, no ponderado y acíclico.
```

Y un grafo de SLAM puede ser:

```text
un grafo de restricciones, normalmente ponderado, con ciclos cuando aparecen loop closures.
```

---

### 1.3.13. Ejemplo conceptual

Supongamos que queremos representar distintas situaciones robóticas mediante grafos.

#### Caso 1: mapa topológico simple

```text
Entrada ---- Pasillo ---- Cocina
              |
            Salón
```

Este grafo podría ser:

- no dirigido,
- no ponderado o ponderado,
- conexo,
- acíclico si no hay rutas alternativas.

#### Caso 2: misión de un robot manipulador

```text
Detectar objeto ---> Acercarse ---> Agarrar ---> Transportar ---> Soltar
```

Este grafo es:

- dirigido,
- normalmente no ponderado,
- acíclico,
- útil para representar dependencias.

#### Caso 3: navegación con costes

```text
A --2-- B --4-- C
 \             /
  ----8--------
```

Este grafo es:

- no dirigido,
- ponderado,
- conexo,
- cíclico.

Aquí puede aplicarse Dijkstra o A* para encontrar el camino de menor coste.

#### Caso 4: Graph SLAM con loop closure

```text
x1 ---- x2 ---- x3 ---- x4
|                         |
+------ loop closure ------+
```

Este grafo es:

- un grafo de restricciones,
- ponderado mediante incertidumbre,
- cíclico por el loop closure,
- usado para optimizar poses.

Este ejemplo muestra por qué no basta con decir “esto es un grafo”. Hay que decir qué tipo de grafo es y qué representa.

---

### 1.3.14. Código del apartado

El código de este apartado está en el script:

- [Ver `03_tipos_de_grafos.py`](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/01_fundamentos/03_tipos_de_grafos.py)

Este script crea varios grafos sencillos para comparar visualmente distintos tipos de grafos. En este apartado solo nos interesa la parte que **crea los grafos** y organiza los ejemplos, no la parte encargada de dibujarlos.

La idea principal es que cada función crea un tipo de grafo distinto:

- un grafo no dirigido,
- un grafo dirigido,
- un grafo ponderado,
- un grafo cíclico,
- un grafo acíclico,
- un grafo no conexo.

Después, la función `crear_tipos_de_grafos()` agrupa todos esos grafos en una colección que se pasa al visualizador.

```python
from pathlib import Path
import sys

import networkx as nx


# Permite importar módulos desde la carpeta Grafos/
CURRENT_DIR = Path(__file__).resolve().parent
GRAFOS_DIR = CURRENT_DIR.parent
sys.path.append(str(GRAFOS_DIR))

from utils.graph_visualizer import GraphVisualizer


def crear_grafo_no_dirigido():
    """
    Crea un grafo no dirigido.

    Una arista no dirigida representa una relación simétrica:
    si A está conectado con B, entonces B también está conectado con A.
    """

    grafo = nx.Graph()

    grafo.add_edges_from([
        ("A", "B"),
        ("B", "C"),
        ("C", "D"),
    ])

    return grafo


def crear_grafo_dirigido():
    """
    Crea un grafo dirigido.

    Una arista dirigida representa una relación con sentido:
    A puede apuntar hacia B sin que necesariamente B apunte hacia A.
    """

    grafo = nx.DiGraph()

    grafo.add_edges_from([
        ("A", "B"),
        ("B", "C"),
        ("A", "D"),
    ])

    return grafo


def crear_grafo_ponderado():
    """
    Crea un grafo ponderado.

    En un grafo ponderado, las aristas tienen un valor asociado.
    Ese valor puede representar distancia, tiempo, coste, energía,
    riesgo o cualquier otra magnitud.
    """

    grafo = nx.Graph()

    grafo.add_edge("A", "B", weight=2)
    grafo.add_edge("B", "C", weight=5)
    grafo.add_edge("A", "C", weight=8)
    grafo.add_edge("C", "D", weight=1)

    return grafo


def crear_grafo_ciclico():
    """
    Crea un grafo cíclico.

    Un grafo tiene un ciclo cuando se puede salir de un nodo,
    recorrer varias aristas y volver al mismo nodo.
    """

    grafo = nx.Graph()

    grafo.add_edges_from([
        ("A", "B"),
        ("B", "C"),
        ("C", "D"),
        ("D", "A"),
    ])

    return grafo


def crear_grafo_aciclico():
    """
    Crea un grafo acíclico.

    Un grafo acíclico no tiene ciclos. Si además es conectado,
    se trata de un árbol.
    """

    grafo = nx.Graph()

    grafo.add_edges_from([
        ("A", "B"),
        ("A", "C"),
        ("C", "D"),
        ("C", "E"),
    ])

    return grafo


def crear_grafo_no_conexo():
    """
    Crea un grafo no conexo.

    Un grafo no conexo tiene al menos dos componentes separadas.
    Es decir, existen nodos entre los que no hay ningún camino.
    """

    grafo = nx.Graph()

    grafo.add_edges_from([
        ("A", "B"),
        ("B", "C"),
        ("D", "E"),
    ])

    grafo.add_node("F")

    return grafo
```

La función siguiente no crea un nuevo tipo de grafo, sino que **organiza todos los ejemplos** para mostrarlos juntos. Además, asigna una descripción breve y posiciones manuales para que la imagen final sea más clara.

```python
def crear_tipos_de_grafos():
    """
    Crea una colección de grafos básicos para comparar visualmente
    distintos tipos de grafos.

    Cada grafo incluye posiciones manuales para que los ejemplos se vean
    claros y no dependan del layout automático.
    """

    return [
        {
            "title": "No dirigido",
            "graph": crear_grafo_no_dirigido(),
            "description": "Relación simétrica",
            "pos": {
                "A": (0.0, 3.0),
                "B": (0.0, 1.0),
                "C": (0.0, -1.0),
                "D": (0.0, -3.0),
            },
        },
        {
            "title": "Dirigido",
            "graph": crear_grafo_dirigido(),
            "description": "Relación con sentido",
            "pos": {
                "A": (0.0, 0.0),
                "B": (-2.7, 1.6),
                "C": (-5.2, 1.6),
                "D": (2.7, -1.6),
            },
        },
        {
            "title": "Ponderado",
            "graph": crear_grafo_ponderado(),
            "description": "Aristas con peso",
            "pos": {
                "A": (3.0, 2.2),
                "B": (-3.0, 2.2),
                "C": (-0.6, 0.0),
                "D": (-1.7, -3.0),
            },
        },
        {
            "title": "Cíclico",
            "graph": crear_grafo_ciclico(),
            "description": "Existe al menos un ciclo",
            "pos": {
                "A": (2.6, 0.0),
                "B": (0.0, 2.6),
                "C": (-2.6, 0.0),
                "D": (0.0, -2.6),
            },
        },
        {
            "title": "Acíclico",
            "graph": crear_grafo_aciclico(),
            "description": "No contiene ciclos",
            "pos": {
                "A": (0.0, 1.1),
                "B": (0.0, 3.2),
                "C": (0.0, -1.0),
                "D": (2.5, -3.0),
                "E": (-2.5, -3.0),
            },
        },
        {
            "title": "No conexo",
            "graph": crear_grafo_no_conexo(),
            "description": "Tiene componentes separadas",
            "pos": {
                "A": (-2.0, 1.6),
                "B": (-2.0, 0.0),
                "C": (-2.0, -1.6),
                "D": (1.4, 0.8),
                "E": (1.4, -0.8),
                "F": (4.0, 0.0),
            },
        },
    ]
```

> **Idea clave:**  
> En este script no se está resolviendo todavía un problema algorítmico. Lo importante es construir ejemplos pequeños y claros para ver cómo cambia la estructura del grafo según el tipo: dirección, peso, ciclos o conectividad.

---

### 1.3.15. Resultado visual del apartado

La imagen generada por el script se encuentra en:

- [Ver imagen en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/01_fundamentos/03_tipos_de_grafos.png)

![Comparativa de tipos de grafos](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/01_fundamentos/03_tipos_de_grafos.png)

En la imagen se comparan seis tipos de grafos básicos:

| Tipo | Qué muestra |
|---|---|
| No dirigido | Las conexiones no tienen sentido de recorrido. La relación entre nodos es simétrica. |
| Dirigido | Las aristas tienen flecha, por lo que la relación va desde un nodo origen hacia un nodo destino. |
| Ponderado | Las aristas tienen valores numéricos, que pueden representar distancia, coste, tiempo, energía o riesgo. |
| Cíclico | Existe al menos un camino que permite salir de un nodo y volver a él. |
| Acíclico | No hay ciclos. En este ejemplo se ve una estructura tipo árbol. |
| No conexo | El grafo está dividido en varias componentes separadas. No todos los nodos tienen camino entre sí. |

Esta visualización sirve como resumen gráfico del apartado. Permite ver rápidamente que todos son grafos, pero no todos tienen las mismas propiedades. Esa diferencia será importante más adelante, porque cada algoritmo necesita unas condiciones concretas. Por ejemplo, Dijkstra trabaja sobre grafos ponderados con pesos no negativos, mientras que el ordenamiento topológico necesita grafos dirigidos acíclicos.

> **Nota:**  
> No se añade vídeo en este apartado porque la imagen comparativa ya muestra de forma clara la diferencia entre los tipos principales de grafos.

### 1.3.16. Aplicación en robótica

Los tipos de grafos aparecen constantemente en robótica.

| Problema robótico | Tipo de grafo habitual | Motivo |
|---|---|---|
| Mapa topológico | No dirigido o dirigido | Representa lugares conectados |
| Navegación con costes | Ponderado | Las rutas tienen distancia, tiempo o riesgo |
| Planificación de tareas | Dirigido y acíclico | Las acciones tienen dependencias |
| Movimiento de un robot | Ponderado | Cada movimiento puede tener coste |
| Graph SLAM | Grafo de restricciones ponderado | Las aristas tienen incertidumbre |
| Multi-robot SLAM | Inicialmente no conexo | Cada robot puede tener su propio grafo |
| Loop closure | Cíclico | El robot vuelve a un lugar ya visitado |

Por ejemplo, en una casa, el grafo de habitaciones podría ser no dirigido y ponderado si cada arista representa la distancia entre habitaciones.

En cambio, una misión como:

```text
buscar objeto → agarrar objeto → transportarlo → soltarlo
```

sería naturalmente un grafo dirigido, porque las acciones deben ocurrir en un orden concreto.

En Graph SLAM, el grafo se vuelve cíclico cuando aparece un cierre de bucle. Ese ciclo no es un error: al contrario, puede ser una fuente de información muy valiosa para corregir la deriva.

---

### 1.3.17. Relación con Graph SLAM

En Graph SLAM no se trabaja con cualquier grafo genérico, sino con un tipo especial de grafo: un **grafo de restricciones**.

En ese grafo:

- los nodos suelen ser poses del robot,
- las aristas son mediciones relativas,
- las aristas tienen incertidumbre,
- los pesos indican la confianza de las mediciones,
- los loop closures añaden ciclos,
- los priors anclan el grafo al sistema de referencia.

Por tanto, Graph SLAM combina varias ideas de este apartado:

| Propiedad | Cómo aparece en Graph SLAM |
|---|---|
| Grafo ponderado | Las restricciones tienen peso o matriz de información |
| Grafo cíclico | Los loop closures crean ciclos |
| Grafo conexo | Las poses deben estar conectadas por restricciones |
| Grafo no conexo | Puede aparecer antes de fusionar mapas multi-robot |
| Dirección | Las mediciones relativas pueden tener un sentido de observación |

Por ejemplo:

```text
x1 ---- x2 ---- x3 ---- x4
|                         |
+------ loop closure ------+
```

La arista de loop closure convierte la trayectoria en un ciclo y permite que el optimizador reparta el error acumulado.

> **Idea clave:**  
> Entender los tipos de grafos ayuda a entender por qué Graph SLAM es un problema de optimización sobre una red de restricciones.

---

### 1.3.18. Errores comunes

| Error | Explicación | Corrección |
|---|---|---|
| Pensar que todos los grafos son iguales | Las propiedades del grafo cambian el análisis | Identificar dirección, pesos, ciclos y conectividad |
| Confundir grafo dirigido con no dirigido | En un grafo dirigido no siempre se puede volver | Mirar si las aristas tienen flecha |
| Ignorar los pesos | En grafos ponderados el camino más corto no siempre tiene menos aristas | Sumar los costes de las aristas |
| Pensar que un grafo no conexo está mal | Puede representar mapas separados o zonas no descubiertas | Analizar sus componentes conexas |
| Considerar siempre malos los ciclos | En SLAM, un ciclo puede ser un loop closure útil | Interpretar el ciclo según el contexto |
| Usar BFS en un grafo ponderado esperando coste mínimo | BFS minimiza número de aristas, no pesos | Usar Dijkstra o A* |
| Usar orden topológico en un grafo con ciclos | El orden topológico requiere un DAG | Comprobar antes si hay ciclos |

---

### 1.3.19. Resumen rápido

- Un grafo puede clasificarse según la dirección de sus aristas, sus pesos, su conectividad y la presencia de ciclos.
- En un grafo no dirigido, las aristas no tienen orientación.
- En un grafo dirigido, las aristas tienen sentido.
- En un grafo no ponderado, todas las conexiones se consideran equivalentes.
- En un grafo ponderado, las aristas tienen coste, distancia, tiempo, riesgo o confianza.
- Un grafo conexo permite llegar de cualquier nodo a cualquier otro.
- Un grafo no conexo tiene varias componentes separadas.
- Un grafo cíclico contiene al menos un ciclo.
- Un grafo acíclico no contiene ciclos.
- En robótica, los grafos ponderados son útiles para navegación.
- En planificación de tareas, suelen aparecer grafos dirigidos acíclicos.
- En Graph SLAM, los pesos representan confianza y los ciclos pueden aparecer por loop closures.

---

### 1.3.20. Conexiones con otras páginas

| Página / Wiki | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Los tipos de grafos se basan en nodos, aristas, grados, vecinos y caminos. |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Profundiza en ciclos, conectividad, componentes conexas, árboles y estructuras internas del grafo. |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS se aplica especialmente sobre grafos no ponderados cuando se quiere minimizar el número de aristas recorridas. |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Dijkstra se aplica sobre grafos ponderados con pesos no negativos para encontrar rutas de coste mínimo. |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* usa grafos ponderados y una heurística para buscar caminos de forma más dirigida hacia un objetivo. |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Los DAGs son grafos dirigidos acíclicos y se usan para representar dependencias y planificación de tareas. |
| [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#63-loop-closure-o-cierre-de-bucle) | Los ciclos en Graph SLAM pueden aparecer cuando el robot reconoce un lugar ya visitado y añade una arista de cierre de bucle. |
| [[ROS2]] | La comunicación entre nodos, la navegación y la planificación pueden interpretarse mediante grafos dirigidos o grafos de tareas. |
| [[Gazebo]] | Los entornos simulados pueden discretizarse como grafos de navegación o mapas topológicos. |
| [[OpenCV]] | Las correspondencias entre características visuales pueden formar grafos de relaciones entre puntos, imágenes u observaciones. |
| [[TFG]] | SLAM, navegación, percepción y simulación combinan distintos tipos de grafos en un proyecto robótico completo. |

---
### 1.3.21. Posibles relaciones con otras disciplinas

| Disciplina | Relación con los tipos de grafos |
|---|---|
| ROS2 | Los flujos entre nodos pueden representarse como grafos dirigidos |
| Gazebo | Los entornos simulados pueden convertirse en grafos de navegación |
| OpenCV | Las correspondencias visuales pueden analizarse como relaciones entre nodos |
| Robot Manipulador | Las configuraciones del robot pueden formar grafos de movimiento |
| Control | Los estados y transiciones pueden modelarse como grafos dirigidos |
| N8N | Los workflows son grafos dirigidos de acciones y dependencias |
| ESP32 / IoT | Las redes de sensores pueden representarse como grafos de comunicación |
| TFG | El SLAM visual, la navegación y la simulación combinan varios tipos de grafos |

---

### 1.3.22. Siguiente lectura recomendada

Después de entender los tipos de grafos, el siguiente paso natural es estudiar cómo se organizan internamente sus caminos, ciclos y componentes.

Lecturas recomendadas:

1. [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles)  
   Para profundizar en caminos, ciclos, conectividad, componentes conexas, árboles y bosques.

2. [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador)  
   Para aprender cómo se guardan los grafos en memoria mediante listas de aristas, listas de adyacencia y matrices.

3. [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs)  
   Para empezar a aplicar algoritmos sobre grafos no ponderados.

4. [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra)  
   Para trabajar con grafos ponderados y rutas de coste mínimo.

5. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar grafos dirigidos acíclicos, dependencias y planificación de tareas.

> **Idea de continuidad:**  
> Este apartado clasifica los grafos. Los siguientes apartados explican cómo analizarlos, representarlos en código y aplicar algoritmos sobre ellos.

---

<a id="1-4-caminos-ciclos-conectividad-y-arboles"></a>

## 1.4. Caminos, ciclos, conectividad y árboles

En los apartados anteriores hemos visto qué es un grafo, cuáles son sus elementos básicos y qué tipos principales de grafos existen. Ahora vamos a estudiar algunas de las estructuras internas más importantes que pueden aparecer dentro de un grafo: **caminos**, **ciclos**, **conectividad** y **árboles**.

Estos conceptos son fundamentales porque permiten responder preguntas como:

- ¿se puede llegar desde un nodo hasta otro?
- ¿qué secuencia de nodos conecta dos puntos?
- ¿existen bucles dentro del grafo?
- ¿el grafo está formado por una sola pieza o por varias partes separadas?
- ¿el grafo conecta todos los nodos sin ciclos?

En robótica, estas preguntas aparecen constantemente. Un robot necesita saber si puede ir desde una habitación hasta otra, si una ruta vuelve a un lugar ya visitado, si un mapa está dividido en zonas desconectadas o si una estructura de navegación tiene redundancia.

---

### Mapa del apartado

```mermaid
flowchart LR
    A[1. Fundamentos de grafos] --> B[1.4. Caminos, ciclos, conectividad y árboles]

    B --> C[Caminos]
    B --> D[Longitud de un camino]
    B --> E[Caminos simples]
    B --> F[Ciclos]
    B --> G[Conectividad]
    B --> H[Componentes conexas]
    B --> I[Árboles]
    B --> J[Bosques]
    B --> K[Aplicación en robótica]
    B --> L[Relación con Graph SLAM]
    B --> M[Ejemplo visual]

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-fundamentos-de-grafos" "Ir a 1. Fundamentos de grafos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles" "Ir a 1.4. Caminos, ciclos, conectividad y árboles"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#144-qué-es-un-camino" "Ir a caminos"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#145-longitud-de-un-camino" "Ir a longitud de un camino"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#146-caminos-simples-y-caminos-no-simples" "Ir a caminos simples"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#147-qué-es-un-ciclo" "Ir a ciclos"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#149-conectividad" "Ir a conectividad"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1410-componentes-conexas" "Ir a componentes conexas"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1411-árboles" "Ir a árboles"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1412-bosques" "Ir a bosques"
    click K "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1417-aplicación-en-robótica" "Ir a aplicación en robótica"
    click L "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1418-relación-con-graph-slam" "Ir a relación con Graph SLAM"
    click M "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1415-resultado-visual-del-apartado" "Ir al resultado visual"
```

---

### 1.4.1. Objetivo del apartado

El objetivo de este apartado es entender cómo se organiza internamente un grafo.

Hasta ahora hemos visto un grafo como un conjunto de nodos y aristas. Sin embargo, cuando empezamos a recorrerlo aparecen estructuras más interesantes:

- un **camino** conecta un nodo con otro mediante una secuencia de aristas;
- un **ciclo** permite volver al nodo de partida;
- la **conectividad** indica si todo el grafo está unido o si tiene partes separadas;
- un **árbol** conecta nodos sin formar ciclos;
- un **bosque** es un conjunto de árboles separados.

Estos conceptos son la base de muchos algoritmos posteriores, especialmente BFS, DFS, Dijkstra, A*, Kruskal y los algoritmos de detección de ciclos.

> **Idea clave:**  
> Un grafo no solo tiene nodos y aristas: también contiene estructuras internas que determinan cómo se puede recorrer, analizar y optimizar.

---

### 1.4.2. Idea intuitiva

Imagina que tienes un mapa de habitaciones:

```text
Entrada ---- Pasillo ---- Cocina
                |
              Salón
                |
           Habitación
```

Un camino desde `Entrada` hasta `Habitación` sería:

```text
Entrada → Pasillo → Salón → Habitación
```

Si además hubiera una conexión desde `Habitación` de vuelta a `Entrada`, podríamos formar un ciclo.

```text
Entrada ---- Pasillo ---- Salón ---- Habitación
   |                                      |
   +--------------------------------------+
```

En ese caso, el robot podría salir de `Entrada`, recorrer varias zonas y volver al mismo punto por otro camino.

Ahora imagina que hay otra zona separada:

```text
Garaje ---- Taller
```

Si esa zona no está conectada con el resto del mapa, el grafo no sería conexo. El robot no podría llegar desde `Entrada` hasta `Garaje` usando las aristas existentes.

Por último, si el grafo conecta todos los nodos pero no tiene ningún ciclo, se comporta como un árbol.

---

### 1.4.3. Por qué estos conceptos son importantes

Los caminos, ciclos, componentes y árboles aparecen en casi cualquier problema real modelado con grafos.

| Concepto | Pregunta que responde | Ejemplo |
|---|---|---|
| Camino | ¿Puedo llegar de un nodo a otro? | Ruta entre dos habitaciones |
| Longitud | ¿Cuánto cuesta llegar? | Número de pasos o distancia total |
| Ciclo | ¿Puedo volver al mismo punto? | Robot que reconoce un lugar visitado |
| Conectividad | ¿Todo el grafo está unido? | Mapa navegable completo o dividido |
| Componente conexa | ¿Qué nodos pertenecen a la misma zona? | Islas separadas dentro de un mapa |
| Árbol | ¿Puedo conectar todo sin ciclos? | Estructura mínima de conexión |
| Bosque | ¿Hay varios árboles separados? | Varias zonas desconectadas |

En los próximos algoritmos, estos conceptos no serán solo definiciones: serán condiciones necesarias para saber qué algoritmo usar y cómo interpretar su resultado.

---

### 1.4.4. Qué es un camino

Un **camino** es una secuencia de nodos conectados por aristas.

Si tenemos el grafo:

```text
A ---- B ---- C ---- D
```

un camino desde `A` hasta `D` es:

```text
A → B → C → D
```

Formalmente, un camino puede escribirse como una secuencia:

```math
v_0, v_1, v_2, ..., v_k
```

donde cada par consecutivo está conectado por una arista:

```math
(v_i, v_{i+1}) \in E
```

En un grafo no dirigido, se puede recorrer una arista en ambos sentidos. En un grafo dirigido, solo se puede recorrer respetando la dirección de la arista.

> **Idea clave:**  
> Un camino es una forma de desplazarse por el grafo siguiendo aristas válidas.

---

### 1.4.5. Longitud de un camino

La **longitud de un camino** puede medirse de varias maneras.

En un grafo no ponderado, la longitud suele ser el número de aristas recorridas.

Por ejemplo:

```text
A ---- B ---- C ---- D
```

El camino:

```text
A → B → C → D
```

tiene longitud `3`, porque atraviesa tres aristas:

```text
A-B, B-C, C-D
```

En un grafo ponderado, la longitud puede ser la suma de los pesos de las aristas.

```text
A --2-- B --5-- C --1-- D
```

La longitud del camino `A → B → C → D` sería:

```math
2 + 5 + 1 = 8
```

En robótica, esta longitud puede representar:

- distancia recorrida,
- tiempo de desplazamiento,
- consumo de batería,
- riesgo,
- penalización por pasar cerca de obstáculos,
- coste de una acción.

---

### 1.4.6. Caminos simples y caminos no simples

Un **camino simple** es un camino que no repite nodos.

Ejemplo:

```text
A → B → C → D
```

Si ningún nodo aparece dos veces, el camino es simple.

Un **camino no simple** puede repetir nodos.

Ejemplo:

```text
A → B → C → B → D
```

Aquí el nodo `B` aparece dos veces, por lo que el camino no es simple.

Los caminos simples son especialmente importantes cuando queremos evitar recorridos redundantes o bucles innecesarios.

> **Aplicación en robótica:**  
> En navegación, normalmente se busca una ruta eficiente y se intenta evitar pasar varias veces por el mismo lugar si no es necesario.

---

### 1.4.7. Qué es un ciclo

Un **ciclo** es un camino que empieza y termina en el mismo nodo, sin repetir otros nodos intermedios.

Ejemplo:

```text
A ---- B
|      |
D ---- C
```

Un ciclo posible es:

```text
A → B → C → D → A
```

El ciclo indica que existe una vuelta cerrada dentro del grafo.

Los ciclos son muy importantes porque introducen redundancia. Si existe un ciclo, puede haber más de una forma de llegar a un mismo lugar.

En robótica, un ciclo puede representar:

- una ruta circular dentro de un mapa,
- un robot que vuelve a una zona ya visitada,
- una trayectoria cerrada,
- un cierre de bucle en SLAM,
- una restricción adicional dentro de un grafo de poses.

---

### 1.4.8. Ciclos buenos y ciclos problemáticos

Los ciclos no son siempre buenos ni siempre malos. Depende del contexto.

| Contexto | Interpretación del ciclo |
|---|---|
| Navegación | Puede ofrecer rutas alternativas |
| Redes de comunicación | Puede aportar redundancia |
| Dependencias de tareas | Puede ser un error lógico |
| Graph SLAM | Puede ayudar a corregir deriva si representa un loop closure correcto |
| Asociación de datos incorrecta | Puede deformar el grafo si el ciclo es falso |

Por ejemplo, en un grafo de tareas, un ciclo puede ser problemático:

```text
A depende de B
B depende de C
C depende de A
```

En ese caso no hay forma de decidir qué tarea va primero.

Pero en un mapa de navegación, un ciclo puede ser positivo porque permite caminos alternativos si una ruta queda bloqueada.

---

### 1.4.9. Conectividad

Un grafo es **conexo** si existe un camino entre cualquier par de nodos.

Ejemplo de grafo conexo:

```text
A ---- B ---- C
      |
      D
```

Desde cualquier nodo se puede llegar a cualquier otro siguiendo aristas.

Por ejemplo:

- de `A` a `D`: `A → B → D`,
- de `C` a `A`: `C → B → A`,
- de `D` a `C`: `D → B → C`.

Un grafo no conexo tiene al menos dos partes separadas.

```text
A ---- B      C ---- D
```

Aquí no hay ningún camino entre `A` y `C`.

> **Idea clave:**  
> La conectividad indica si el grafo está formado por una sola pieza o por varias partes separadas.

---

### 1.4.10. Componentes conexas

Una **componente conexa** es una parte del grafo donde todos los nodos están conectados entre sí.

Ejemplo:

```text
A ---- B ---- C      D ---- E      F
```

Este grafo tiene tres componentes conexas:

```text
Componente 1: {A, B, C}
Componente 2: {D, E}
Componente 3: {F}
```

El nodo `F` está solo, por lo que forma una componente de un único nodo.

En robótica, las componentes conexas pueden aparecer cuando:

- un mapa tiene zonas inaccesibles,
- una puerta está cerrada,
- un obstáculo divide el entorno,
- varios robots tienen mapas separados,
- todavía no se ha encontrado una conexión entre dos regiones.

---

### 1.4.11. Árboles

Un **árbol** es un grafo que cumple dos propiedades:

1. Es conexo.
2. No tiene ciclos.

Ejemplo:

```text
      A
     / \
    B   C
       / \
      D   E
```

Todos los nodos están conectados, pero no hay ninguna forma de salir de un nodo y volver a él siguiendo un ciclo.

Los árboles son importantes porque representan una forma mínima de conectar nodos.

Si un grafo tiene `n` nodos y es un árbol, entonces tiene exactamente:

```math
n - 1
```

aristas.

Por ejemplo, un árbol con `5` nodos tiene `4` aristas.

> **Idea clave:**  
> Un árbol conecta todos los nodos sin redundancia.

---

### 1.4.12. Bosques

Un **bosque** es un conjunto de árboles desconectados.

Ejemplo:

```text
A ---- B ---- C      D ---- E
```

Este grafo no es un árbol porque no es conexo. Sin embargo, cada componente es un árbol. Por eso el grafo completo es un bosque.

En otras palabras:

```text
Bosque = varios árboles separados
```

Los bosques aparecen cuando hay varias estructuras conectadas internamente pero separadas entre sí.

En robótica multi-robot, cada robot puede tener inicialmente su propio árbol o grafo local, y más adelante esos grafos pueden conectarse mediante restricciones entre robots.

---

### 1.4.13. Comparativa rápida

| Concepto | Tiene que estar conectado | Puede tener ciclos | Idea principal |
|---|---:|---:|---|
| Camino | No necesariamente todo el grafo | Puede formar parte de un ciclo | Secuencia de nodos conectados |
| Ciclo | Solo necesita una vuelta cerrada | Sí | Camino que vuelve al inicio |
| Grafo conexo | Sí | Puede tener o no | Todos los nodos se alcanzan entre sí |
| Componente conexa | Sí, dentro de esa componente | Puede tener o no | Parte conectada del grafo |
| Árbol | Sí | No | Conecta todo sin ciclos |
| Bosque | No globalmente | No dentro de cada árbol | Conjunto de árboles separados |

Esta tabla sirve para separar conceptos que a veces se confunden. Un árbol no es simplemente un grafo con forma de árbol visual; formalmente debe ser conexo y acíclico.

---

### 1.4.14. Ejemplo conceptual

El código de este apartado está en el repositorio dentro de la carpeta de fundamentos de grafos:

- [04_caminos_ciclos_conectividad_y_arboles.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/01_fundamentos/04_caminos_ciclos_conectividad_y_arboles.py)

Este script construye un grafo didáctico pensado para mostrar, en una única figura, varios conceptos importantes: caminos, ciclos, árboles, bosque, componentes conexas y vértices aislados.

La parte principal del código es la función que crea el grafo:

```python

def crear_grafo_caminos_ciclos_conectividad_y_arboles():
    """
    Crea un grafo grande y didáctico para ilustrar:
    - caminos,
    - ciclos,
    - árboles,
    - bosque,
    - conectividad,
    - componentes no conexas,
    - vértices aislados.

    Estructura general:
    1. Componente principal conexa:
       - ciclo superior de 6 nodos,
       - dos subárboles unidos al ciclo.

    2. Dos árboles desconectados entre sí:
       - árbol 1,
       - árbol 2.
       Juntos forman un bosque.

    3. Dos vértices aislados:
       - cada uno es una componente separada,
       - ayudan a mostrar que el grafo completo no es conexo.
    """

    grafo = nx.Graph()

    # --- Ciclo principal superior ---
    grafo.add_edges_from([
        ("A", "B"),
        ("B", "C"),
        ("C", "D"),
        ("D", "E"),
        ("E", "F"),
        ("F", "A"),
    ])

    # --- Subárbol izquierdo unido al ciclo ---
    grafo.add_edges_from([
        ("F", "G"),
        ("G", "H"),
        ("G", "I"),
    ])

    # --- Subárbol derecho unido al ciclo ---
    grafo.add_edges_from([
        ("E", "J"),
        ("J", "K"),
        ("J", "L"),
    ])

    # --- Árbol desconectado 1 ---
    grafo.add_edges_from([
        ("M", "N"),
        ("M", "O"),
        ("O", "P"),
    ])

    # --- Árbol desconectado 2 ---
    grafo.add_edges_from([
        ("Q", "R"),
        ("Q", "S"),
    ])

    # --- Vértices aislados ---
    grafo.add_node("T")
    grafo.add_node("U")

    return grafo
```

El grafo se crea como un `nx.Graph()`, es decir, como un grafo no dirigido. Después se añaden diferentes grupos de aristas para representar estructuras distintas:

| Parte del grafo | Qué representa |
|---|---|
| `A-B-C-D-E-F-A` | Ciclo principal |
| `F-G-H` y `F-G-I` | Subárbol unido al ciclo por el nodo `F` |
| `E-J-K` y `E-J-L` | Subárbol unido al ciclo por el nodo `E` |
| `M-N-O-P` | Árbol desconectado 1 |
| `Q-R-S` | Árbol desconectado 2 |
| `T` y `U` | Vértices aislados |

También se define una función que calcula qué elementos se quieren destacar visualmente:

```python

def calcular_elementos_destacados(grafo):
    """
    Define las estructuras que se quieren destacar en la visualización.
    """

    ciclo = [("A", "B"), ("B", "C"), ("C", "D"), ("D", "E"), ("E", "F"), ("F", "A")]

    camino_destacado = ["H", "G", "F", "A", "B", "C", "D", "E", "J", "L"]

    cajas = [
        {
            "nodes": ["A", "B", "C", "D", "E", "F"],
            "label": "Ciclo",
            "color": "tab:blue",
            "pad_x": 0.8,
            "pad_y": 0.7,
        },
        {
            "nodes": ["G", "H", "I"],
            "label": "Subárbol unido al ciclo",
            "color": "tab:green",
            "pad_x": 0.7,
            "pad_y": 0.7,
        },
        {
            "nodes": ["J", "K", "L"],
            "label": "Subárbol unido al ciclo",
            "color": "tab:green",
            "pad_x": 0.7,
            "pad_y": 0.7,
        },
        {
            "nodes": ["M", "N", "O", "P"],
            "label": "Árbol 1",
            "color": "tab:orange",
            "pad_x": 0.8,
            "pad_y": 0.8,
        },
        {
            "nodes": ["Q", "R", "S"],
            "label": "Árbol 2",
            "color": "tab:orange",
            "pad_x": 0.8,
            "pad_y": 0.8,
        },
        {
            "nodes": ["T"],
            "label": "Vértice aislado",
            "color": "tab:red",
            "pad_x": 0.7,
            "pad_y": 0.7,
        },
        {
            "nodes": ["U"],
            "label": "Vértice aislado",
            "color": "tab:red",
            "pad_x": 0.7,
            "pad_y": 0.7,
        },
    ]

    componentes = list(nx.connected_components(grafo))
    num_componentes = len(componentes)

    notas = [
        "El camino resaltado en rojo conecta dos hojas del componente principal.",
        "La parte superior contiene un ciclo.",
        "Los nodos M-N-O-P forman un árbol y Q-R-S forman otro árbol.",
        "Árbol 1 y Árbol 2 forman un bosque porque están desconectados entre sí.",
        f"El grafo completo no es conexo: tiene {num_componentes} componentes conexas.",
        "T y U son vértices aislados.",
    ]

    return {
        "cycle_edges": ciclo,
        "highlighted_path": camino_destacado,
        "structure_boxes": cajas,
        "notes": notas,
    }
```

Esta función no modifica el grafo, sino que define qué partes se van a interpretar como ciclo, camino, árboles, bosque o vértices aislados. Además, calcula el número de componentes conexas usando:

```python
componentes = list(nx.connected_components(grafo))
```

Esa línea es importante porque permite comprobar matemáticamente que el grafo completo **no es conexo**.

---

### 1.4.16. Resultado visual del apartado

La imagen generada por el script se guarda en el repositorio en:

- [04_caminos_ciclos_conectividad_y_arboles.png](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/01_fundamentos/04_caminos_ciclos_conectividad_y_arboles.png)

![Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/01_fundamentos/04_caminos_ciclos_conectividad_y_arboles.png?raw=true)

En la figura se observa un grafo diseñado para reunir varios conceptos en una sola visualización:

- La parte superior, formada por los nodos `A`, `B`, `C`, `D`, `E` y `F`, contiene un **ciclo**.
- Desde ese ciclo salen dos **subárboles**, uno por la izquierda a través de `F-G-H-I` y otro por la derecha a través de `E-J-K-L`.
- El camino resaltado en rojo va desde `H` hasta `L`, pasando por parte del subárbol izquierdo, el ciclo superior y el subárbol derecho.
- Los nodos `M`, `N`, `O` y `P` forman un árbol separado del componente principal.
- Los nodos `Q`, `R` y `S` forman otro árbol separado.
- Los nodos `T` y `U` son vértices aislados.

El resultado de terminal muestra explícitamente las componentes conexas detectadas:

```text
Componentes conexas:
  Componente 1: ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L']
  Componente 2: ['M', 'N', 'O', 'P']
  Componente 3: ['Q', 'R', 'S']
  Componente 4: ['T']
  Componente 5: ['U']
```

Esto confirma que el grafo completo **no es conexo**, porque no existe un camino entre cualquier par de nodos. Por ejemplo, no hay forma de ir desde `A` hasta `M`, ni desde `Q` hasta `U`, siguiendo aristas del grafo.

La terminal también muestra el camino destacado:

```text
Camino destacado:
  H -> G -> F -> A -> B -> C -> D -> E -> J -> L
```

Este camino empieza en una hoja del subárbol izquierdo (`H`), entra en el ciclo por `F`, recorre parte del ciclo superior y sale hacia el subárbol derecho hasta `L`.

Finalmente, se muestra el ciclo destacado:

```text
Ciclo destacado:
  A-B | B-C | C-D | D-E | E-F | F-A
```

Este ciclo indica que se puede salir de `A`, recorrer una secuencia de aristas y volver de nuevo a `A` sin repetir aristas dentro del ciclo:

```text
A -> B -> C -> D -> E -> F -> A
```

> En este apartado no se añadirá vídeo demostrativo. La imagen y la salida por terminal son suficientes para mostrar los conceptos principales de caminos, ciclos, conectividad, árboles, bosque y vértices aislados.

### 1.4.17. Aplicación en robótica

Estos conceptos aparecen de forma natural en robótica móvil, manipulación, planificación de tareas y SLAM.

| Concepto | Aplicación robótica |
|---|---|
| Camino | Ruta entre dos lugares del mapa |
| Longitud de camino | Distancia, tiempo o energía necesaria para moverse |
| Ciclo | Ruta alternativa o vuelta a un lugar ya visitado |
| Conectividad | Saber si todas las zonas del mapa son alcanzables |
| Componente conexa | Zona separada por obstáculos o puertas cerradas |
| Árbol | Estructura mínima de exploración o búsqueda |
| Bosque | Varias regiones separadas del entorno |

Ejemplo en navegación:

```text
Entrada ---- Pasillo ---- Cocina
                |
              Salón
```

Si el robot está en `Entrada` y quiere ir a `Cocina`, necesita encontrar un camino. Si el grafo no es conexo y `Cocina` está en otra componente, el robot no podrá llegar sin una nueva conexión.

Ejemplo en exploración:

Un robot puede construir inicialmente un árbol de exploración: cada nueva posición descubierta se conecta con la posición anterior. Más adelante, si reconoce un lugar ya visitado, aparece un ciclo.

---

### 1.4.18. Relación con Graph SLAM

En Graph SLAM, los conceptos de camino, ciclo y conectividad tienen una interpretación muy importante.

Un pose graph inicial construido solo con odometría suele parecerse a una cadena:

```text
x1 ---- x2 ---- x3 ---- x4 ---- x5
```

Aquí hay un camino claro desde `x1` hasta `x5`, pero no hay ciclos.

Cuando el robot vuelve a reconocer un lugar anterior, se añade una arista de cierre de bucle:

```text
x1 ---- x2 ---- x3 ---- x4 ---- x5
|                              |
+---------- loop closure -------+
```

Esa nueva arista crea un ciclo dentro del grafo. Este ciclo es muy útil porque introduce una restricción adicional que permite repartir el error acumulado de la odometría.

La conectividad también es esencial. Si el grafo de poses tiene varias componentes desconectadas, no existe una relación suficiente entre todas las poses. En SLAM multi-robot, cada robot puede tener su propio grafo separado hasta que se detecta una coincidencia entre mapas.

> **Idea clave:**  
> En Graph SLAM, los ciclos no son solo una propiedad teórica: pueden representar cierres de bucle que corrigen deriva.

---

### 1.4.19. Errores comunes

| Error | Explicación |
|---|---|
| Confundir camino con arista | Una arista conecta dos nodos directamente; un camino puede usar varias aristas |
| Pensar que todo ciclo es malo | En navegación o SLAM, los ciclos pueden aportar información útil |
| Confundir grafo conexo con grafo completo | Un grafo conexo solo exige que haya caminos entre nodos; no exige que todos estén conectados directamente |
| Pensar que un árbol es cualquier grafo con forma jerárquica | Formalmente debe ser conexo y no tener ciclos |
| Olvidar los nodos aislados | Un nodo sin aristas también forma una componente conexa |
| Confundir bosque con árbol | Un bosque tiene varias componentes, cada una de ellas con estructura de árbol |

---

### 1.4.20. Resumen rápido

- Un **camino** es una secuencia de nodos conectados por aristas.
- La **longitud** de un camino puede ser el número de aristas o la suma de pesos.
- Un **camino simple** no repite nodos.
- Un **ciclo** es un camino que empieza y termina en el mismo nodo.
- Un grafo es **conexo** si existe un camino entre cualquier par de nodos.
- Una **componente conexa** es una parte conectada del grafo.
- Un **árbol** es un grafo conexo y sin ciclos.
- Un **bosque** es un conjunto de árboles desconectados.
- En robótica, estos conceptos ayudan a entender rutas, mapas, exploración y conectividad.
- En Graph SLAM, los ciclos pueden representar loop closures que ayudan a corregir deriva.

---

### 1.4.21. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#11-qué-es-un-grafo-y-por-qué-es-útil) | Introduce la idea general de vértices y aristas |
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Define vértices, aristas, vecinos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Clasifica grafos según dirección, pesos, ciclos y conectividad |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Usa caminos y niveles para recorrer el grafo |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | Permite detectar ciclos y explorar caminos |
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal) | Usa árboles para conectar todos los nodos con coste mínimo |
| [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#63-loop-closure-o-cierre-de-bucle) | Relaciona ciclos con corrección de deriva en SLAM |

---

### 1.4.22. Posibles relaciones con otras disciplinas

| Disciplina | Relación con caminos, ciclos, conectividad y árboles |
|---|---|
| ROS2 | Los nodos y conexiones de un sistema pueden analizarse como grafos de comunicación |
| Gazebo | Los mundos simulados pueden convertirse en mapas topológicos navegables |
| OpenCV / Visión | La asociación de características entre imágenes puede generar grafos de correspondencias |
| SLAM | Los ciclos representan cierres de bucle y las componentes indican submapas conectados o separados |
| Control | Los árboles de decisión y grafos de estados pueden representar estrategias de control |
| Robot Manipulador | La planificación puede construir árboles de configuraciones válidas |
| N8N / Automatización | Los flujos de trabajo suelen ser grafos dirigidos de tareas |
| ESP32 / IoT | Una red de dispositivos puede analizarse mediante conectividad y caminos |

---

### 1.4.23. Siguiente lectura recomendada

Después de este apartado, la siguiente lectura recomendada es:

1. [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador)
2. [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs)
3. [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs)
4. [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal)

Estas lecturas continúan directamente desde los conceptos de caminos, ciclos y árboles hacia su uso algorítmico.

<a id="2-representacion-computacional-de-grafos"></a>

# 2. Representación computacional de grafos

Cómo pasar del dibujo conceptual de un grafo a estructuras de datos que pueda procesar un algoritmo.

## Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    G([Grafos])
    SEC2["2. Representación computacional de grafos"]
    G --> SEC2
    SEC2 --> SEC2_1["2.1. Cómo representar un grafo en un ordenador"]

    classDef root fill:#f3f0ff,stroke:#6f42c1,stroke-width:2px;
    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;
    class G root;
    class SEC2 section;
    class SEC2_1 item;
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#grafos" "Ir a Grafos"
    click SEC2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-representacion-computacional-de-grafos" "Ir a 2. Representación computacional de grafos"
    click SEC2_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-1-como-representar-un-grafo-en-un-ordenador" "Ir a 2.1. Cómo representar un grafo en un ordenador"
```

<a id="2-1-como-representar-un-grafo-en-un-ordenador"></a>

## 2.1. Cómo representar un grafo en un ordenador

> Un grafo puede dibujarse como nodos unidos por aristas, pero un programa no trabaja directamente con el dibujo. Para poder aplicar algoritmos como BFS, DFS, Dijkstra, A*, detección de ciclos u optimización de grafos, primero hay que representar el grafo mediante estructuras de datos.

---

### 2.1.1. Mapa del apartado

```mermaid
flowchart LR
    A[2. Representación computacional de grafos]
    B[2.1. Cómo representar un grafo en un ordenador]

    B1[Lista de aristas]
    B2[Lista de adyacencia]
    B3[Matriz de adyacencia]
    B4[Matriz ponderada]
    B5[Matriz de incidencia]
    B6[Coste computacional]
    B7[Robótica y SLAM]

    A --> B
    B --> B1
    B --> B2
    B --> B3
    B --> B4
    B --> B5
    B --> B6
    B --> B7

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2-representación-computacional-de-grafos" "Ir a 2. Representación computacional de grafos"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador" "Ir a 2.1. Cómo representar un grafo en un ordenador"
    click B1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#214-lista-de-aristas" "Ir a 2.1.4. Lista de aristas"
    click B2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#215-lista-de-adyacencia" "Ir a 2.1.5. Lista de adyacencia"
    click B3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#216-matriz-de-adyacencia" "Ir a 2.1.6. Matriz de adyacencia"
    click B4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#217-matriz-ponderada" "Ir a 2.1.7. Matriz ponderada"
    click B5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#218-matriz-de-incidencia" "Ir a 2.1.8. Matriz de incidencia"
    click B6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2111-relación-con-la-complejidad-computacional" "Ir a 2.1.11. Relación con la complejidad computacional"
    click B7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#2113-aplicación-en-robótica" "Ir a 2.1.13. Aplicación en robótica"
```

---

### 2.1.2. Idea principal

Hasta ahora hemos visto los grafos como dibujos formados por vértices y aristas. Sin embargo, cuando se programa un algoritmo, el ordenador no ve una imagen como esta:

```text
A ---- B ---- C
      |
      D
```

El ordenador necesita una representación interna que indique de forma explícita:

- qué vértices existen;
- qué aristas conectan esos vértices;
- si las aristas tienen dirección;
- si las aristas tienen peso;
- cómo acceder de forma eficiente a los vecinos de un nodo;
- cómo recorrer el grafo sin depender del dibujo.

> **Idea clave:**  
> El dibujo sirve para entender el grafo visualmente, pero los algoritmos trabajan sobre estructuras de datos.

Por eso, una parte fundamental de la teoría de grafos consiste en saber cómo representar un grafo en memoria.

---

### 2.1.3. Grafo de ejemplo

Para explicar las representaciones computacionales vamos a usar un grafo pequeño no dirigido:

```text
A ---- B ---- C
      |
      D
```

Este grafo tiene:

```text
V = {A, B, C, D}
```

```text
E = {(A, B), (B, C), (B, D)}
```

Donde:

- `V` es el conjunto de vértices;
- `E` es el conjunto de aristas;
- `A` está conectado con `B`;
- `B` está conectado con `A`, `C` y `D`;
- `C` está conectado con `B`;
- `D` está conectado con `B`.

Este mismo grafo puede representarse de varias formas diferentes en un ordenador.

---

### 2.1.4. Lista de aristas

La representación más directa consiste en guardar una lista con todas las aristas del grafo.

Para el grafo anterior:

```python
aristas = [
    ("A", "B"),
    ("B", "C"),
    ("B", "D"),
]
```

Esta representación dice explícitamente qué pares de nodos están conectados.

#### Ventajas

- Es sencilla.
- Es fácil de leer.
- Es útil cuando solo se quiere recorrer la lista de conexiones.
- Ocupa poca memoria si el grafo tiene pocas aristas.

#### Desventajas

- Para saber los vecinos de un nodo hay que recorrer toda la lista.
- No es la más eficiente para algoritmos que preguntan constantemente: “¿qué vecinos tiene este nodo?”.

Por ejemplo, si queremos saber los vecinos de `B`, tendríamos que revisar todas las aristas y detectar en cuáles aparece `B`.

> **Idea clave:**  
> La lista de aristas es simple, pero no siempre es la mejor para recorrer grafos eficientemente.

---

### 2.1.5. Lista de adyacencia

La lista de adyacencia guarda, para cada nodo, la lista de sus vecinos.

Para el mismo grafo:

```python
adyacencia = {
    "A": ["B"],
    "B": ["A", "C", "D"],
    "C": ["B"],
    "D": ["B"],
}
```

Aquí ya no se pregunta “¿en qué aristas aparece `B`?”, sino directamente:

```python
adyacencia["B"]
```

Y obtenemos:

```python
["A", "C", "D"]
```

#### Ventajas

- Es muy eficiente para obtener vecinos.
- Es una de las representaciones más usadas en algoritmos de grafos.
- Funciona muy bien en grafos grandes y dispersos.
- Es natural para BFS, DFS, Dijkstra y A*.

#### Desventajas

- Comprobar si existe una arista concreta puede requerir buscar dentro de la lista de vecinos.
- Si el grafo es muy denso, puede haber muchas listas largas.

> **Idea clave:**  
> La lista de adyacencia es especialmente útil cuando los algoritmos necesitan explorar vecinos.

---

### 2.1.6. Matriz de adyacencia

Otra forma de representar el grafo es mediante una matriz.

Si ordenamos los nodos como:

```text
A, B, C, D
```

La matriz de adyacencia sería:

```text
      A  B  C  D
   A  0  1  0  0
   B  1  0  1  1
   C  0  1  0  0
   D  0  1  0  0
```

También puede escribirse como:

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
1 & 0 & 1 & 1 \\
0 & 1 & 0 & 0 \\
0 & 1 & 0 & 0
\end{bmatrix}
```

Cada celda indica si hay conexión entre dos nodos.

Por ejemplo:

- `A[A, B] = 1` significa que `A` está conectado con `B`.
- `A[A, C] = 0` significa que `A` no está conectado directamente con `C`.

En un grafo no dirigido, la matriz es simétrica:

```text
Si A está conectado con B, entonces B está conectado con A.
```

#### Ventajas

- Permite comprobar rápidamente si existe una arista entre dos nodos.
- Es muy útil en formulaciones matemáticas.
- Se puede trabajar bien con álgebra lineal.

#### Desventajas

- Ocupa mucha memoria en grafos grandes.
- Si el grafo tiene pocos enlaces, habrá muchos ceros.
- No siempre es eficiente para recorrer vecinos.

> **Idea clave:**  
> La matriz de adyacencia es cómoda para consultar conexiones, pero puede desperdiciar memoria en grafos dispersos.

---

### 2.1.7. Matriz ponderada

Cuando las aristas tienen pesos, la matriz puede guardar el valor de cada conexión.

Supongamos este grafo ponderado:

```text
A --2-- B --5-- C
      |
      3
      |
      D
```

La matriz ponderada sería:

```text
      A   B   C   D
   A  0   2   ∞   ∞
   B  2   0   5   3
   C  ∞   5   0   ∞
   D  ∞   3   ∞   0
```

Aquí:

- `0` puede representar distancia de un nodo a sí mismo;
- un número representa el peso de una arista;
- `∞` indica que no hay conexión directa.

En Python, a veces se usa:

```python
float("inf")
```

para representar infinito.

Los pesos pueden representar:

| Peso | Significado posible |
|---|---|
| Distancia | Metros entre dos lugares |
| Tiempo | Segundos necesarios para desplazarse |
| Coste | Penalización de una ruta |
| Energía | Consumo estimado |
| Riesgo | Probabilidad de colisión o fallo |
| Incertidumbre | Fiabilidad de una medición |

> **Idea clave:**  
> En un grafo ponderado, una arista no solo indica conexión: también indica cuánto cuesta, pesa o importa esa conexión.

---

### 2.1.8. Matriz de incidencia

La matriz de incidencia representa la relación entre nodos y aristas.

En vez de tener filas y columnas de nodos, se usan:

- filas para vértices;
- columnas para aristas.

Por ejemplo, para el grafo:

```text
A ---- B ---- C
```

con aristas:

```text
e1 = (A, B)
e2 = (B, C)
```

La matriz de incidencia puede escribirse como:

```text
      e1  e2
   A  1   0
   B  1   1
   C  0   1
```

En grafos dirigidos, también se pueden usar signos:

```text
-1 = sale del nodo
+1 = entra al nodo
 0 = no participa
```

Por ejemplo:

```text
A ---> B ---> C
```

podría representarse como:

```text
      e1  e2
   A -1   0
   B  1  -1
   C  0   1
```

#### ¿Para qué sirve?

La matriz de incidencia es menos intuitiva al principio, pero es muy útil en:

- teoría algebraica de grafos;
- redes eléctricas;
- flujos;
- restricciones;
- optimización;
- problemas donde importan relaciones entre variables y restricciones.

> **Idea clave:**  
> La matriz de incidencia conecta directamente nodos con aristas, por eso aparece en formulaciones matemáticas más avanzadas.

---

### 2.1.9. Comparación entre representaciones

No existe una única representación perfecta. Cada una es útil en contextos distintos.

| Representación | Qué guarda | Ventaja principal | Desventaja principal |
|---|---|---|---|
| Lista de aristas | Pares de nodos conectados | Muy simple | Buscar vecinos puede ser lento |
| Lista de adyacencia | Vecinos de cada nodo | Muy eficiente para recorrer | Consultar una arista exacta puede requerir búsqueda |
| Matriz de adyacencia | Conexión entre cada par de nodos | Consulta rápida de aristas | Mucho consumo de memoria |
| Matriz ponderada | Coste entre pares de nodos | Útil para caminos mínimos | También puede ser grande |
| Matriz de incidencia | Relación nodo-arista | Muy útil matemáticamente | Menos intuitiva |

---

### 2.1.10. Grafos dispersos y grafos densos

La elección de representación depende mucho de si el grafo es **disperso** o **denso**.

#### Grafo disperso

Un grafo disperso tiene pocas aristas en comparación con el número máximo posible.

Ejemplo:

```text
A ---- B ---- C ---- D ---- E
```

Aquí cada nodo está conectado solo con unos pocos vecinos.

En este caso suele convenir usar:

```text
lista de adyacencia
```

#### Grafo denso

Un grafo denso tiene muchas aristas.

Ejemplo:

```text
A conectado con B, C, D, E
B conectado con C, D, E
C conectado con D, E
...
```

En este caso puede tener sentido usar:

```text
matriz de adyacencia
```

porque hay muchas conexiones y consultar si dos nodos están conectados puede ser muy frecuente.

> **Idea clave:**  
> En grafos grandes y dispersos, las listas de adyacencia suelen ser más eficientes que las matrices.

---

### 2.1.11. Relación con la complejidad computacional

La representación elegida afecta directamente al coste de los algoritmos.

Supongamos:

```text
n = número de vértices
m = número de aristas
```

Entonces:

| Operación | Lista de aristas | Lista de adyacencia | Matriz de adyacencia |
|---|---:|---:|---:|
| Guardar el grafo | O(m) | O(n + m) | O(n²) |
| Consultar vecinos | O(m) | O(grado del nodo) | O(n) |
| Consultar si existe una arista | O(m) | O(grado del nodo) | O(1) |
| Recorrer todas las aristas | O(m) | O(n + m) | O(n²) |

Esto explica por qué muchos algoritmos usan listas de adyacencia.

Por ejemplo, BFS y DFS necesitan mirar los vecinos de cada nodo. Si los vecinos están guardados directamente, el algoritmo es mucho más eficiente.

> **Idea clave:**  
> La estructura de datos no es un detalle secundario: puede cambiar mucho la eficiencia del algoritmo.

---

### 2.1.12. Qué representación usar en cada caso

Una regla práctica sería:

| Caso | Representación recomendada |
|---|---|
| Grafo pequeño y fácil de inspeccionar | Lista de aristas |
| Recorridos BFS/DFS | Lista de adyacencia |
| Dijkstra o A* en grafos grandes | Lista de adyacencia con pesos |
| Consultar muchas veces si dos nodos están conectados | Matriz de adyacencia |
| Trabajar con álgebra lineal | Matrices |
| Formular restricciones matemáticas | Matriz de incidencia o estructuras tipo factor graph |
| Graph SLAM grande | Estructuras dispersas |

No se trata de memorizar una regla fija, sino de entender qué necesita el algoritmo.

---

### 2.1.13. Aplicación en robótica

En robótica, los grafos pueden llegar a ser grandes. Por ejemplo:

- un mapa topológico puede tener muchas habitaciones, pasillos o zonas;
- un planificador puede generar miles de configuraciones posibles;
- un grafo de tareas puede tener muchas dependencias;
- un sistema multi-robot puede crear conexiones entre mapas distintos;
- un sistema de SLAM puede generar miles de poses y restricciones.

Por eso, representar bien el grafo es importante.

#### Ejemplo: navegación

Un mapa topológico puede guardarse como lista de adyacencia:

```python
mapa = {
    "Entrada": ["Pasillo"],
    "Pasillo": ["Entrada", "Cocina", "Salón"],
    "Cocina": ["Pasillo"],
    "Salón": ["Pasillo", "Habitación"],
    "Habitación": ["Salón"],
}
```

Esto permite responder rápidamente:

```text
¿A qué lugares puede ir el robot desde el Pasillo?
```

Respuesta:

```python
["Entrada", "Cocina", "Salón"]
```

#### Ejemplo: planificación

Si cada nodo representa una configuración del robot, la lista de adyacencia permite saber qué movimientos son posibles desde una configuración actual.

#### Ejemplo: rutas con coste

Si las aristas tienen pesos, podemos guardar:

```python
mapa = {
    "Entrada": [("Pasillo", 2)],
    "Pasillo": [("Entrada", 2), ("Cocina", 5), ("Salón", 3)],
}
```

Aquí el robot no solo sabe a dónde puede ir, sino también cuánto cuesta ir.

---

### 2.1.14. Aplicación en Graph SLAM

En Graph SLAM, la representación computacional es todavía más importante.

Un grafo de SLAM puede tener:

- vértices que representan poses del robot;
- vértices que representan landmarks;
- aristas que representan odometría;
- aristas que representan observaciones;
- aristas de loop closure;
- priors;
- pesos asociados a la incertidumbre de cada medición.

Conceptualmente podríamos imaginar:

```text
x1 ---- x2 ---- x3 ---- x4
 |                    |
 +---- loop closure ---+
```

Pero internamente el sistema necesita guardar:

- qué variables existen;
- qué restricciones conectan qué variables;
- qué medición contiene cada restricción;
- qué matriz de información pesa cada medición;
- qué bloques de la matriz global se ven afectados por cada arista.

En SLAM real, las matrices suelen ser muy grandes, pero también muy dispersas.

Esto ocurre porque una arista normalmente conecta pocas variables:

```text
odometría: conecta xi con xj
landmark: conecta xi con Lj
prior: afecta solo a xi
```

Por eso, en Graph SLAM no se suelen usar matrices densas completas, sino estructuras dispersas y representaciones eficientes.

> **Idea clave:**  
> Graph SLAM no solo necesita teoría de grafos: también necesita representar el grafo de forma eficiente para poder optimizarlo.

---

### 2.1.15. Código previsto del apartado

El código de este apartado está en el repositorio:

- [01_representaciones_grafo.py](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/02_representacion_computacional/01_representaciones_grafo.py)

Este script crea **el mismo grafo** usando distintas representaciones computacionales. La idea importante no es dibujar grafos distintos, sino comprobar que una misma estructura matemática puede almacenarse de varias formas diferentes.

En este ejemplo se parte siempre de los mismos nodos y de las mismas aristas ponderadas:

```python

def obtener_nodos():
    """
    Devuelve los nodos del grafo en un orden fijo.

    Mantener un orden fijo es importante para que las matrices sean
    fáciles de leer.
    """

    return ["A", "B", "C", "D", "E"]


def obtener_aristas_ponderadas():
    """
    Devuelve las aristas ponderadas del grafo.

    Cada tupla tiene la forma:

        (origen, destino, peso)

    El grafo será no dirigido.
    """

    return [
        ("A", "B", 2),
        ("A", "C", 4),
        ("B", "D", 3),
        ("C", "D", 1),
        ("C", "E", 5),
        ("D", "E", 2),
    ]
```

A partir de esa información común, el script reconstruye el grafo de varias maneras.

### Crear el grafo desde una lista de aristas

La lista de aristas es una de las formas más directas de construir un grafo: se indican explícitamente las conexiones entre nodos y, en este caso, el peso de cada conexión.

```python

def crear_grafo_desde_lista_de_aristas():
    """
    Crea el grafo usando una lista de aristas ponderadas.

    Esta es una de las formas más directas de construir un grafo.
    """

    grafo = nx.Graph()
    grafo.add_nodes_from(obtener_nodos())
    grafo.add_weighted_edges_from(obtener_aristas_ponderadas())

    return grafo
```

### Crear el grafo desde una lista de adyacencia

La lista de adyacencia organiza la información desde el punto de vista de cada nodo: para cada nodo se indican sus vecinos y el peso de cada conexión.

```python

def crear_grafo_desde_lista_de_adyacencia():
    """
    Crea el mismo grafo usando una lista/diccionario de adyacencia.

    Cada nodo guarda sus vecinos y el peso de la conexión.
    """

    lista_adyacencia = {
        "A": {"B": 2, "C": 4},
        "B": {"A": 2, "D": 3},
        "C": {"A": 4, "D": 1, "E": 5},
        "D": {"B": 3, "C": 1, "E": 2},
        "E": {"C": 5, "D": 2},
    }

    grafo = nx.Graph()
    grafo.add_nodes_from(obtener_nodos())

    for nodo, vecinos in lista_adyacencia.items():
        for vecino, peso in vecinos.items():
            grafo.add_edge(nodo, vecino, weight=peso)

    return grafo
```

### Crear el grafo desde una matriz ponderada

La matriz ponderada almacena las conexiones en forma de tabla. Si hay una arista entre dos nodos, se guarda su peso. Si no hay conexión directa, se usa `0`.

```python

def crear_matriz_ponderada():
    """
    Crea la matriz ponderada del grafo.

    Un 0 indica que no hay arista directa entre dos nodos.
    Un valor distinto de 0 indica el peso de la arista.
    """

    nodos = obtener_nodos()
    indice = {nodo: i for i, nodo in enumerate(nodos)}

    matriz = np.zeros((len(nodos), len(nodos)), dtype=int)

    for origen, destino, peso in obtener_aristas_ponderadas():
        i = indice[origen]
        j = indice[destino]

        matriz[i, j] = peso
        matriz[j, i] = peso

    return matriz


def crear_grafo_desde_matriz_ponderada():
    """
    Crea el mismo grafo a partir de una matriz ponderada.
    """

    nodos = obtener_nodos()
    matriz = crear_matriz_ponderada()

    grafo = nx.Graph()
    grafo.add_nodes_from(nodos)

    for i, origen in enumerate(nodos):
        for j, destino in enumerate(nodos):
            peso = matriz[i, j]

            if j > i and peso != 0:
                grafo.add_edge(origen, destino, weight=int(peso))

    return grafo
```

### Crear el grafo desde una matriz de incidencia

La matriz de incidencia relaciona nodos con aristas. Cada columna representa una arista y cada fila representa un nodo. En un grafo no dirigido, una columna tendrá dos unos: uno para cada nodo extremo de la arista.

```python

def crear_matriz_incidencia():
    """
    Crea la matriz de incidencia del grafo.

    En un grafo no dirigido:
    - cada columna representa una arista,
    - cada fila representa un nodo,
    - aparece un 1 si el nodo pertenece a esa arista.
    """

    nodos = obtener_nodos()
    aristas = obtener_aristas_ponderadas()

    indice_nodos = {nodo: i for i, nodo in enumerate(nodos)}

    matriz = np.zeros((len(nodos), len(aristas)), dtype=int)

    for j, (origen, destino, _) in enumerate(aristas):
        matriz[indice_nodos[origen], j] = 1
        matriz[indice_nodos[destino], j] = 1

    return matriz


def crear_grafo_desde_matriz_incidencia():
    """
    Crea el mismo grafo a partir de una matriz de incidencia.

    Para reconstruir los pesos, usamos la lista de aristas original como
    referencia. En un caso real, los pesos podrían almacenarse en una lista
    adicional asociada a cada columna de la matriz de incidencia.
    """

    nodos = obtener_nodos()
    aristas = obtener_aristas_ponderadas()
    matriz_incidencia = crear_matriz_incidencia()

    grafo = nx.Graph()
    grafo.add_nodes_from(nodos)

    for columna in range(matriz_incidencia.shape[1]):
        filas_con_uno = np.where(matriz_incidencia[:, columna] == 1)[0]

        if len(filas_con_uno) != 2:
            continue

        origen = nodos[filas_con_uno[0]]
        destino = nodos[filas_con_uno[1]]
        peso = aristas[columna][2]

        grafo.add_edge(origen, destino, weight=peso)

    return grafo
```

### Comprobar que todos los grafos son equivalentes

Aunque se hayan creado desde estructuras de datos distintas, el resultado debe ser el mismo: mismos nodos, mismas aristas y mismos pesos.

```python

def comprobar_grafos_equivalentes(grafos):
    """
    Comprueba que todos los grafos generados tienen los mismos nodos,
    las mismas aristas y los mismos pesos.
    """

    grafo_referencia = grafos[0]

    for grafo in grafos[1:]:
        if set(grafo.nodes()) != set(grafo_referencia.nodes()):
            return False

        for origen, destino, datos in grafo_referencia.edges(data=True):
            if not grafo.has_edge(origen, destino):
                return False

            peso_referencia = datos["weight"]
            peso_actual = grafo[origen][destino]["weight"]

            if peso_referencia != peso_actual:
                return False

    return True
```

La idea fundamental del código es esta:

```text
Distintas representaciones internas
        ↓
Misma información estructural
        ↓
Mismo grafo resultante
```

---

### 2.1.16. Resultado visual previsto

La ejecución del script genera la siguiente imagen:

![Representaciones computacionales de un mismo grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/02_representacion_computacional/01_representaciones_grafo.png?raw=true)

En la imagen se muestra el **mismo grafo** construido desde cuatro representaciones diferentes:

1. **Lista de aristas**: se indican directamente las conexiones y sus pesos.
2. **Lista de adyacencia**: cada nodo almacena sus vecinos.
3. **Matriz ponderada**: una tabla guarda el peso entre pares de nodos.
4. **Matriz de incidencia**: una tabla relaciona nodos con aristas.

Lo importante es que los cuatro dibujos superiores son equivalentes. Cambia la forma de guardar la información, pero no cambia el grafo que representa esa información.

### Salida por terminal

El script también imprime por terminal un resumen de las representaciones generadas:

```text
=== Representación computacional de grafos ===
Número de nodos: 5
Número de aristas: 6
¿Todos los grafos generados son equivalentes?: True

--- Lista de aristas ---
Lista de aristas:
(A, B, peso=2)
(A, C, peso=4)
(B, D, peso=3)
(C, D, peso=1)
(C, E, peso=5)
(D, E, peso=2)

--- Lista de adyacencia ---
Lista de adyacencia:
A: B(2), C(4)
B: A(2), D(3)
C: A(4), D(1), E(5)
D: B(3), C(1), E(2)
E: C(5), D(2)

--- Matriz ponderada ---
Matriz ponderada:
      A   B   C   D   E
  A   0   2   4   0   0
  B   2   0   0   3   0
  C   4   0   0   1   5
  D   0   3   1   0   2
  E   0   0   5   2   0

--- Matriz de incidencia ---
Matriz de incidencia:
     e1  e2  e3  e4  e5  e6
  A   1   1   0   0   0   0
  B   1   0   1   0   0   0
  C   0   1   0   1   1   0
  D   0   0   1   1   0   1
  E   0   0   0   0   1   1
```

La línea más importante de la salida es:

```text
¿Todos los grafos generados son equivalentes?: True
```

Esto confirma que las cuatro representaciones almacenan la misma estructura. Desde el punto de vista matemático, todas describen el mismo grafo. Desde el punto de vista computacional, cada representación tiene ventajas y desventajas según el problema.

Por ejemplo:

- La **lista de aristas** es simple y directa.
- La **lista de adyacencia** es muy útil para recorrer vecinos.
- La **matriz ponderada** permite consultar rápidamente pesos entre pares de nodos.
- La **matriz de incidencia** es útil en formulaciones más algebraicas o en problemas donde interesa relacionar nodos con aristas.

> En este apartado no se añadirá vídeo. El subapartado correspondiente se eliminará de la wiki.

### 2.1.17. Errores comunes

| Error | Explicación | Corrección |
|---|---|---|
| Pensar que el dibujo es la representación real | El dibujo es solo una visualización | Distinguir entre grafo visual y estructura de datos |
| Usar matriz de adyacencia para grafos enormes dispersos | Puede desperdiciar mucha memoria | Usar lista de adyacencia |
| Confundir lista de aristas con lista de adyacencia | Una guarda conexiones; la otra vecinos por nodo | Compararlas con ejemplos pequeños |
| Olvidar los pesos | En muchos problemas reales las aristas no son equivalentes | Usar estructuras que guarden pesos |
| Ignorar la dirección | Un grafo dirigido no se recorre igual que uno no dirigido | Usar `DiGraph` o una estructura equivalente |
| Elegir una estructura sin pensar en el algoritmo | La representación afecta al coste computacional | Elegir según el uso: recorrer, consultar, optimizar, etc. |

---

### 2.1.18. Resumen rápido

- Un grafo puede dibujarse, pero los algoritmos necesitan estructuras de datos.
- La lista de aristas guarda pares de nodos conectados.
- La lista de adyacencia guarda los vecinos de cada nodo.
- La matriz de adyacencia indica si existe conexión entre cada par de nodos.
- La matriz ponderada guarda costes o pesos entre nodos.
- La matriz de incidencia relaciona vértices con aristas.
- La mejor representación depende del tamaño del grafo, su densidad y el algoritmo usado.
- En robótica suelen aparecer grafos grandes y dispersos.
- En Graph SLAM la representación eficiente es fundamental para poder optimizar.

---

### 2.1.19. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#11-qué-es-un-grafo-y-por-qué-es-útil) | Introduce la idea general de grafo |
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Define vértices, aristas, vecinos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Explica grafos dirigidos, ponderados, conexos, etc. |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Usa vecinos del grafo, normalmente desde lista de adyacencia |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | También depende de recorrer vecinos eficientemente |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Necesita grafos ponderados y acceso a vecinos con pesos |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Usa estructuras similares a Dijkstra más una heurística |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Necesita representar poses y restricciones eficientemente |

---

### 2.1.20. Posibles relaciones con otras disciplinas

| Disciplina | Relación |
|---|---|
| Programación | Implementar grafos requiere estructuras como listas, diccionarios y matrices |
| Python | Librerías como `NetworkX`, `NumPy` y `SciPy` permiten crear y manipular grafos |
| Matemáticas | Las matrices de adyacencia e incidencia conectan grafos con álgebra lineal |
| Robótica móvil | Los mapas topológicos se representan como grafos computacionales |
| ROS2 | Los nodos, topics y dependencias pueden entenderse como relaciones de grafo |
| Gazebo | Los entornos simulados pueden transformarse en mapas o grafos de navegación |
| OpenCV | Algunas tareas de visión usan grafos para matching, segmentación o SLAM |
| Optimización | Los grafos de restricciones necesitan estructuras eficientes y dispersas |
| Graph SLAM | Las poses y mediciones se almacenan como nodos y aristas optimizables |

---

### 2.1.21. Siguiente lectura recomendada

Después de este apartado, tiene sentido continuar con:

1. [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs)
2. [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs)
3. [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra)

Estos apartados usan directamente las representaciones computacionales vistas aquí, especialmente la lista de adyacencia y las estructuras ponderadas.

<a id="3-algoritmos-fundamentales-en-grafos"></a>

# 3. Algoritmos fundamentales en grafos

Algoritmos clásicos para recorrer grafos, encontrar caminos, conectar nodos, analizar dependencias, calcular flujos y medir importancia dentro de redes.

## Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    G([Grafos])
    SEC3["3. Algoritmos fundamentales en grafos"]
    G --> SEC3
    SEC3 --> SEC3_1["3.1. Búsqueda en anchura: BFS"]
    SEC3 --> SEC3_2["3.2. Búsqueda en profundidad: DFS"]
    SEC3 --> SEC3_3["3.3. Caminos mínimos con Dijkstra"]
    SEC3 --> SEC3_4["3.4. Caminos mínimos con A*"]
    SEC3 --> SEC3_5["3.5. Otros algoritmos de caminos mínimos"]
    SEC3 --> SEC3_6["3.6. Árboles de expansión mínima:<br/>Prim<br/>y Kruskal"]
    SEC3 --> SEC3_7["3.7. Union-Find y componentes conectadas"]
    SEC3 --> SEC3_8["3.8. Grafos dirigidos acíclicos<br/>y ordenamiento topológico"]
    SEC3 --> SEC3_9["3.9. Flujo máximo y cortes mínimos"]
    SEC3 --> SEC3_10["3.10. Centralidad, PageRank y comunidades"]

    classDef root fill:#f3f0ff,stroke:#6f42c1,stroke-width:2px;
    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;
    class G root;
    class SEC3 section;
    class SEC3_1 item;
    class SEC3_2 item;
    class SEC3_3 item;
    class SEC3_4 item;
    class SEC3_5 item;
    class SEC3_6 item;
    class SEC3_7 item;
    class SEC3_8 item;
    class SEC3_9 item;
    class SEC3_10 item;
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#grafos" "Ir a Grafos"
    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC3_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs" "Ir a 3.1. Búsqueda en anchura: BFS"
    click SEC3_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs" "Ir a 3.2. Búsqueda en profundidad: DFS"
    click SEC3_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra" "Ir a 3.3. Caminos mínimos con Dijkstra"
    click SEC3_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-a-star" "Ir a 3.4. Caminos mínimos con A*"
    click SEC3_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-5-otros-algoritmos-de-caminos-minimos" "Ir a 3.5. Otros algoritmos de caminos mínimos"
    click SEC3_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-6-arboles-de-expansion-minima-prim-y-kruskal" "Ir a 3.6. Árboles de expansión mínima: Prim y Kruskal"
    click SEC3_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-7-union-find-y-componentes-conectadas" "Ir a 3.7. Union-Find y componentes conectadas"
    click SEC3_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico" "Ir a 3.8. Grafos dirigidos acíclicos y ordenamiento topológico"
    click SEC3_9 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-9-flujo-maximo-y-cortes-minimos" "Ir a 3.9. Flujo máximo y cortes mínimos"
    click SEC3_10 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-10-centralidad-pagerank-y-comunidades" "Ir a 3.10. Centralidad, PageRank y comunidades"
```

<a id="3-1-busqueda-en-anchura-bfs"></a>

## 3.1. Búsqueda en anchura: BFS

La **búsqueda en anchura**, conocida normalmente como **BFS** por sus siglas en inglés (*Breadth-First Search*), es uno de los algoritmos fundamentales para recorrer grafos.

La idea principal de BFS es muy sencilla:

> Empezar en un nodo inicial y explorar primero todos sus vecinos directos, después los vecinos de esos vecinos, después los vecinos del siguiente nivel, y así sucesivamente.

Es decir, BFS no se mete profundamente por una rama desde el principio. En lugar de eso, avanza por **capas** o **niveles**.

Este algoritmo es especialmente importante porque permite encontrar el **camino con menor número de aristas** entre un nodo origen y otros nodos cuando el grafo **no tiene pesos** o cuando todas las aristas tienen el mismo coste.

---

### 3.1.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    BFS["3.1. Búsqueda en anchura: BFS"]

    SEC3 --> BFS

    BFS --> I["Idea intuitiva"]
    BFS --> N["Exploración por niveles"]
    BFS --> Q["Cola FIFO"]
    BFS --> C["Camino mínimo sin pesos"]
    BFS --> R["Aplicaciones en robótica"]
    BFS --> CODE["Código e imagen"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,BFS section;
    class I,N,Q,C,R,CODE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click BFS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs" "Ir a 3.1. Búsqueda en anchura: BFS"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#313-intuición-inicial" "Ir a 3.1.3. Intuición inicial"
    click N "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#316-la-idea-de-niveles" "Ir a 3.1.6. La idea de niveles"
    click Q "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#317-estructura-de-datos-principal-cola-fifo" "Ir a 3.1.7. Estructura de datos principal: cola FIFO"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3112-camino-mínimo-en-grafos-no-ponderados" "Ir a 3.1.12. Camino mínimo en grafos no ponderados"
    click R "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3117-aplicaciones-en-robótica" "Ir a 3.1.17. Aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3122-código-del-apartado" "Ir a 3.1.22. Código del apartado"
```

---

---

### 3.1.2. Objetivo del apartado

El objetivo de este apartado es entender qué hace BFS, por qué explora el grafo por niveles y en qué situaciones resulta útil.

Al terminar este apartado deberías poder responder a preguntas como:

- ¿Qué significa recorrer un grafo?
- ¿Qué diferencia hay entre visitar un nodo y descubrir un nodo?
- ¿Por qué BFS necesita una cola?
- ¿Qué significa que BFS explore por niveles?
- ¿Por qué BFS encuentra caminos mínimos en grafos no ponderados?
- ¿Cómo se puede aplicar BFS a navegación robótica básica?

Este apartado marca el comienzo de los algoritmos de grafos. Hasta ahora hemos visto qué es un grafo, sus elementos, sus tipos, sus caminos y sus representaciones computacionales. Ahora empezamos a **hacer operaciones algorítmicas** sobre ellos.

---

### 3.1.3. Intuición inicial

Imagina que estás en una habitación de una casa y quieres explorar todas las habitaciones conectadas.

Puedes hacerlo de dos maneras:

1. Entrar en una habitación, luego en otra, luego en otra, hasta llegar al fondo de un pasillo.
2. Mirar primero todas las habitaciones directamente conectadas a la habitación actual, después las que están a dos pasos, después las que están a tres pasos, etc.

BFS usa la segunda estrategia.

Si el nodo inicial es `A`, BFS visita primero todos los nodos que están a distancia 1 de `A`, después todos los que están a distancia 2, después los de distancia 3, etc.

Ejemplo conceptual:

```text
Nivel 0: A
Nivel 1: B, C, D
Nivel 2: E, F, G
Nivel 3: H, I
```

La idea de **nivel** es fundamental.

Un nodo está en el nivel 0 si es el nodo inicial.  
Un nodo está en el nivel 1 si se puede llegar a él usando una arista.  
Un nodo está en el nivel 2 si se puede llegar a él usando dos aristas.  
Y así sucesivamente.

---

### 3.1.4. Qué significa recorrer un grafo

Recorrer un grafo significa visitar sus nodos siguiendo las aristas.

Dado un grafo:

```text
A ---- B ---- D
|      |
C ---- E
```

Un recorrido desde `A` podría visitar:

```text
A, B, C, D, E
```

Pero no todos los recorridos son iguales.

BFS impone una regla concreta:

> Siempre se visitan antes los nodos más cercanos al origen.

Eso hace que BFS sea ideal cuando queremos saber qué nodos están a una cierta distancia del nodo inicial o cuando queremos encontrar el camino con menor número de pasos.

---

### 3.1.5. Diferencia entre descubrir y visitar un nodo

Cuando se explica BFS, es útil separar dos ideas:

| Concepto | Significado |
|---|---|
| Descubrir un nodo | Encontrar el nodo como vecino de otro nodo ya procesado |
| Visitar o procesar un nodo | Sacar el nodo de la cola y explorar sus vecinos |

Por ejemplo, si estamos en `A` y sus vecinos son `B` y `C`, entonces `B` y `C` quedan descubiertos.

Pero BFS no explora inmediatamente todos los vecinos de `B`. Primero sigue el orden de la cola.

Esta diferencia evita visitar el mismo nodo varias veces y permite mantener un orden claro de exploración.

---

### 3.1.6. La idea de niveles

BFS construye una especie de expansión circular alrededor del nodo inicial.

Si empezamos en `A`, el algoritmo puede verse así:

```text
Nivel 0:
A

Nivel 1:
B, C

Nivel 2:
D, E, F

Nivel 3:
G
```

Esto significa que:

- `B` y `C` están a 1 arista de `A`.
- `D`, `E` y `F` están a 2 aristas de `A`.
- `G` está a 3 aristas de `A`.

Por eso BFS puede calcular distancias en grafos sin pesos.

En un grafo no ponderado, cada arista equivale a un paso. Si BFS llega por primera vez a un nodo en el nivel 3, eso significa que no existe ningún camino de 1 o 2 aristas hacia ese nodo desde el origen.

---

### 3.1.7. Estructura de datos principal: cola FIFO

BFS necesita una **cola**.

Una cola funciona con la regla **FIFO**:

```text
First In, First Out
```

Es decir:

```text
El primero que entra es el primero que sale.
```

Esto es exactamente lo que permite explorar por niveles.

Si desde `A` descubrimos primero `B`, `C` y `D`, se meten en la cola en ese orden:

```text
Cola: [B, C, D]
```

Después se procesa `B`, luego `C`, luego `D`.

Mientras se procesan esos nodos, se añaden sus vecinos no visitados al final de la cola.

Ejemplo:

```text
Inicio:
Cola: [A]

Procesar A:
Cola: [B, C]

Procesar B:
Cola: [C, D]

Procesar C:
Cola: [D, E]
```

La cola es la razón por la que BFS no se va directamente hasta el fondo de una rama.

---

### 3.1.8. Ejemplo simple de BFS

Supongamos este grafo:

```text
        A
      / | \
     B  C  D
     |     |
     E     F
```

Si empezamos en `A`, BFS haría algo parecido a esto:

```text
1. Visitar A
2. Descubrir B, C, D
3. Visitar B
4. Descubrir E
5. Visitar C
6. Visitar D
7. Descubrir F
8. Visitar E
9. Visitar F
```

Un posible orden de visita sería:

```text
A, B, C, D, E, F
```

Lo importante no es solo el orden exacto, porque puede depender del orden en que estén guardados los vecinos, sino la propiedad general:

> BFS visita todos los nodos de un nivel antes de pasar al nivel siguiente.

---

### 3.1.9. Pseudocódigo de BFS

El algoritmo puede expresarse de forma sencilla:

```text
BFS(grafo, inicio):
    crear cola vacía
    crear conjunto de visitados

    añadir inicio a la cola
    marcar inicio como visitado

    mientras la cola no esté vacía:
        nodo_actual = sacar primer nodo de la cola
        procesar nodo_actual

        para cada vecino de nodo_actual:
            si vecino no está visitado:
                marcar vecino como visitado
                añadir vecino a la cola
```

La idea esencial es:

1. Sacar un nodo de la cola.
2. Explorar sus vecinos.
3. Añadir a la cola los vecinos no visitados.
4. Repetir.

---

### 3.1.10. BFS paso a paso

Tomemos este grafo:

```text
A ---- B ---- D
|      |
C ---- E
```

Vecinos:

```text
A: B, C
B: A, D, E
C: A, E
D: B
E: B, C
```

Si empezamos en `A`:

| Paso | Nodo procesado | Cola antes de procesar | Nodos descubiertos nuevos | Cola después |
|---|---|---|---|---|
| 1 | A | `[A]` | B, C | `[B, C]` |
| 2 | B | `[B, C]` | D, E | `[C, D, E]` |
| 3 | C | `[C, D, E]` | ninguno | `[D, E]` |
| 4 | D | `[D, E]` | ninguno | `[E]` |
| 5 | E | `[E]` | ninguno | `[]` |

El recorrido sería:

```text
A → B → C → D → E
```

Y los niveles serían:

```text
Nivel 0: A
Nivel 1: B, C
Nivel 2: D, E
```

---

### 3.1.11. BFS como árbol de recorrido

Cuando BFS recorre un grafo, implícitamente puede construir un **árbol de recorrido**.

Ese árbol muestra desde qué nodo se descubrió cada nodo nuevo.

En el ejemplo anterior:

```text
A descubre B y C
B descubre D y E
```

El árbol BFS sería:

```text
      A
     / \
    B   C
   / \
  D   E
```

Este árbol es útil porque permite reconstruir caminos desde el nodo inicial hasta cualquier otro nodo alcanzable.

Por ejemplo, si queremos reconstruir el camino desde `A` hasta `E`, miramos los predecesores:

```text
E fue descubierto desde B
B fue descubierto desde A
```

Por tanto:

```text
A → B → E
```

---

### 3.1.12. Camino mínimo en grafos no ponderados

Una de las propiedades más importantes de BFS es que encuentra el camino con menor número de aristas en grafos no ponderados.

Esto ocurre porque BFS explora por niveles.

Si el algoritmo encuentra un nodo en el nivel 2, significa que ha encontrado un camino de 2 aristas. Y como los niveles 0 y 1 ya fueron explorados antes, no puede existir un camino más corto que todavía no se haya considerado.

Por ejemplo:

```text
A ---- B ---- D
|            /
C ---- E ---
```

Puede haber varios caminos de `A` a `D`:

```text
A → B → D
A → C → E → D
```

BFS encontrará primero:

```text
A → B → D
```

porque tiene menos aristas.

Esto no significa que BFS encuentre el camino de menor distancia física si las aristas tienen pesos distintos. Para eso necesitaremos algoritmos como **Dijkstra** o **A\***.

---

### 3.1.13. BFS en grafos ponderados

BFS puede ejecutarse sobre un grafo con pesos, pero **no usa esos pesos**.

Eso significa que BFS solo minimiza el número de aristas, no el coste acumulado.

Ejemplo:

```text
A --100-- B
A --1---- C --1---- B
```

BFS podría elegir:

```text
A → B
```

porque tiene una sola arista.

Pero el camino de menor coste sería:

```text
A → C → B
```

porque su coste total es:

```text
1 + 1 = 2
```

mientras que el camino directo cuesta `100`.

Por tanto:

| Situación | Algoritmo adecuado |
|---|---|
| Todas las aristas cuestan igual | BFS |
| Las aristas tienen pesos positivos | Dijkstra |
| Hay pesos y una heurística hacia el objetivo | A* |

---

### 3.1.14. Complejidad computacional

La complejidad de BFS suele expresarse como:

```text
O(V + E)
```

Donde:

- `V` es el número de vértices.
- `E` es el número de aristas.

Esto significa que BFS visita cada nodo como máximo una vez y analiza cada arista como máximo una vez.

Por eso BFS es eficiente para grafos grandes, siempre que el grafo esté bien representado.

Normalmente se implementa usando una **lista de adyacencia**, porque permite acceder rápidamente a los vecinos de cada nodo.

Si se usa una matriz de adyacencia, puede ser menos eficiente en grafos dispersos, porque hay que revisar muchas posiciones aunque no haya aristas.

---

### 3.1.15. Relación con listas de adyacencia

BFS depende directamente de una operación:

```text
obtener los vecinos del nodo actual
```

Por eso la lista de adyacencia es una representación muy natural para BFS.

Ejemplo:

```text
A: B, C
B: A, D, E
C: A, E
D: B
E: B, C
```

Cuando BFS procesa `B`, simplemente mira:

```text
B: A, D, E
```

y decide cuáles de esos vecinos todavía no han sido visitados.

Esta relación conecta este apartado con el apartado anterior:

- [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador)

---

### 3.1.16. Aplicaciones generales de BFS

BFS aparece en muchos problemas clásicos:

| Aplicación | Uso de BFS |
|---|---|
| Encontrar camino mínimo sin pesos | Busca el camino con menos aristas |
| Comprobar conectividad | Permite saber qué nodos son alcanzables desde un origen |
| Componentes conexas | Repetir BFS desde nodos no visitados permite encontrar componentes |
| Laberintos simples | Encuentra la salida si cada movimiento cuesta lo mismo |
| Redes sociales | Calcula grados de separación entre personas |
| Sistemas de estados | Explora estados alcanzables desde un estado inicial |
| Grafos de dependencias simples | Recorre relaciones por niveles |

La idea común en todas estas aplicaciones es la misma:

> Expandir la búsqueda desde un origen de forma ordenada por distancia en número de pasos.

---

### 3.1.17. Aplicaciones en robótica

En robótica, BFS puede usarse en casos donde el entorno se representa como un grafo no ponderado o donde todos los movimientos tienen el mismo coste.

Ejemplos:

| Problema robótico | Uso de BFS |
|---|---|
| Mapa de celdas | Buscar una ruta si moverse entre celdas cuesta igual |
| Mapa topológico | Encontrar una secuencia de habitaciones o zonas |
| Exploración | Expandir desde la posición actual por niveles |
| Alcanzabilidad | Saber qué zonas del mapa son accesibles |
| Componentes libres | Separar zonas conectadas y zonas aisladas |
| Planificación simple | Buscar una secuencia mínima de acciones si todas cuestan lo mismo |

Ejemplo de mapa discreto:

```text
S . . # .
# # . # .
. . . . G
```

Donde:

- `S` es el inicio.
- `G` es el objetivo.
- `#` son obstáculos.
- `.` son celdas libres.

Si cada movimiento cuesta igual, BFS puede encontrar el camino con menor número de pasos desde `S` hasta `G`.

---

### 3.1.18. BFS y navegación en mapas sin pesos

Supongamos que un robot se mueve por una casa y cada habitación está conectada con otras habitaciones:

```text
Entrada ---- Pasillo ---- Cocina
               |
             Salón
               |
          Habitación
```

Si el robot empieza en `Entrada`, BFS exploraría:

```text
Nivel 0: Entrada
Nivel 1: Pasillo
Nivel 2: Cocina, Salón
Nivel 3: Habitación
```

Esto permite responder:

```text
¿Cuántos pasos mínimos necesita el robot para llegar a Habitación?
```

Respuesta:

```text
3 aristas
```

El camino sería:

```text
Entrada → Pasillo → Salón → Habitación
```

En un mapa real, no siempre todas las rutas tienen el mismo coste. Puede haber pasillos más largos, zonas peligrosas o restricciones dinámicas. En esos casos, BFS deja de ser suficiente y pasamos a algoritmos ponderados como Dijkstra o A*.

---

### 3.1.19. BFS frente a DFS

BFS se suele comparar con DFS.

| Característica | BFS | DFS |
|---|---|---|
| Estrategia | Explora por niveles | Explora en profundidad |
| Estructura usada | Cola FIFO | Pila o recursión |
| Camino mínimo sin pesos | Sí | No necesariamente |
| Memoria | Puede usar más memoria | Puede usar menos memoria en algunos casos |
| Uso típico | Distancias mínimas sin pesos | Exploración profunda, ciclos, backtracking |

BFS es más adecuado cuando importa la distancia mínima en número de pasos.

DFS es más adecuado cuando queremos explorar ramas completas, detectar ciclos o hacer backtracking.

---

### 3.1.20. Limitaciones de BFS

BFS es muy útil, pero no sirve para todo.

Limitaciones principales:

| Limitación | Explicación |
|---|---|
| No usa pesos | Si las aristas tienen costes distintos, BFS puede dar una ruta mala |
| Puede consumir mucha memoria | En grafos muy ramificados, la cola puede crecer mucho |
| No usa heurística | Explora por niveles aunque el objetivo esté claramente en una dirección |
| Depende de la representación | Necesita acceder eficientemente a vecinos |
| No resuelve optimización continua | No sirve directamente para problemas como Graph SLAM |

La limitación más importante para robótica es que BFS no distingue entre rutas más largas, más peligrosas o más costosas si todas aparecen como simples aristas.

---

### 3.1.21. Errores comunes

| Error | Explicación |
|---|---|
| Pensar que BFS siempre encuentra el camino más corto | Solo lo hace en grafos no ponderados o con pesos iguales |
| No marcar nodos visitados | Puede provocar bucles infinitos en grafos con ciclos |
| Marcar visitado demasiado tarde | Puede hacer que el mismo nodo entre varias veces en la cola |
| Confundir cola con pila | Si se usa una pila, el comportamiento se parece a DFS |
| Ignorar el orden de vecinos | El orden exacto de visita puede cambiar según cómo estén guardados los vecinos |
| Usar BFS para rutas con costes distintos | Para eso es mejor Dijkstra o A* |

Una regla práctica:

> Si todas las aristas cuestan lo mismo, BFS es una opción razonable. Si las aristas tienen costes distintos, probablemente necesitas otro algoritmo.

---

### 3.1.22. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `01_busqueda_anchura_bfs.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/01_busqueda_anchura_bfs.py)

El script está guardado en:

```text
Grafos/03_algoritmos/01_busqueda_anchura_bfs.py
```

Este archivo realiza tres tareas principales:

1. construye el grafo no dirigido usado en el ejemplo;
2. ejecuta BFS desde el vértice inicial `A`;
3. registra el estado del algoritmo después de cada operación para poder estudiar cómo cambian la cola FIFO, los niveles, los nodos descubiertos y el árbol BFS.

#### Creación del grafo del ejemplo

La función `crear_grafo_bfs()` construye un grafo de veinte vértices organizado visualmente en cuatro niveles.

```python
def crear_grafo_bfs():
    """
    Crea un grafo no dirigido suficientemente grande para visualizar BFS.

    El grafo tiene cuatro niveles claros desde el vértice A:
    - nivel 0: A,
    - nivel 1: B, C, D,
    - nivel 2: E, F, G, H, I, J,
    - nivel 3: K, L, M, N, O, P, Q, R, S, T.

    También se incluyen algunas aristas laterales entre nodos del mismo
    nivel. Estas aristas muestran que BFS no vuelve a insertar en la cola
    un vértice que ya fue descubierto.
    """

    grafo = nx.Graph()

    grafo.add_edges_from([
        # Nivel 0 -> nivel 1
        ("A", "B"),
        ("A", "C"),
        ("A", "D"),

        # Nivel 1 -> nivel 2
        ("B", "E"),
        ("B", "F"),
        ("C", "G"),
        ("C", "H"),
        ("D", "I"),
        ("D", "J"),

        # Nivel 2 -> nivel 3
        ("E", "K"),
        ("E", "L"),
        ("F", "M"),
        ("G", "N"),
        ("G", "O"),
        ("H", "P"),
        ("I", "Q"),
        ("I", "R"),
        ("J", "S"),
        ("J", "T"),

        # Aristas laterales que no cambian los niveles BFS
        ("F", "G"),
        ("H", "I"),
        ("O", "P"),
        ("R", "S"),
    ])

    return grafo
```

Las aristas principales generan una estructura por capas desde `A`. Las aristas laterales conectan vértices que ya pertenecen al mismo nivel y permiten comprobar que BFS no introduce dos veces en la cola un nodo que ya ha sido descubierto.

#### Registro de los estados del algoritmo

Para representar BFS paso a paso se utiliza la función `crear_estado()`:

```python
def crear_estado(
    current,
    discovered,
    processed,
    queue,
    levels,
    tree_edges,
    message,
    active_edge=None,
):
    """
    Crea una copia inmutable del estado actual de BFS.

    Es importante copiar conjuntos, listas y diccionarios porque el
    algoritmo continúa modificándolos en los pasos posteriores.
    """

    return {
        "current": current,
        "discovered": set(discovered),
        "processed": set(processed),
        "queue": list(queue),
        "levels": dict(levels),
        "tree_edges": list(tree_edges),
        "active_edge": active_edge,
        "message": message,
    }
```

Cada estado guarda:

| Campo | Información almacenada |
|---|---|
| `current` | Vértice que se está procesando |
| `discovered` | Vértices que ya han sido descubiertos |
| `processed` | Vértices cuyo conjunto de vecinos ya se ha examinado |
| `queue` | Contenido de la cola FIFO en ese instante |
| `levels` | Distancia en número de aristas desde el vértice inicial |
| `tree_edges` | Aristas que forman el árbol BFS |
| `active_edge` | Arista examinada en el paso actual |
| `message` | Explicación breve de la operación realizada |

La copia de las estructuras es importante. Si se guardasen directamente las mismas listas, conjuntos y diccionarios, todos los estados terminarían mostrando únicamente el resultado final.

#### Ejecución de BFS paso a paso

La función principal que calcula BFS es `ejecutar_bfs_por_pasos()`:

```python
from collections import deque


def ejecutar_bfs_por_pasos(grafo, vertice_inicial):
    """
    Ejecuta BFS y registra todos los estados necesarios para animarlo.

    La cola usada es FIFO:
    - se extrae por la izquierda con popleft(),
    - los nuevos vecinos se insertan por la derecha con append().

    Cada vecino nuevo genera un estado independiente. Así se observa cómo
    los vértices se descubren uno a uno y cómo cambia la cola.
    """

    if vertice_inicial not in grafo:
        raise ValueError(
            f"El vértice inicial {vertice_inicial!r} no existe en el grafo."
        )

    cola = deque([vertice_inicial])

    descubiertos = {vertice_inicial}
    procesados = set()

    niveles = {
        vertice_inicial: 0,
    }

    padres = {
        vertice_inicial: None,
    }

    aristas_arbol = []
    orden_bfs = []
    estados = []

    estados.append(
        crear_estado(
            current=None,
            discovered=descubiertos,
            processed=procesados,
            queue=cola,
            levels=niveles,
            tree_edges=aristas_arbol,
            message=(
                f"Se introduce {vertice_inicial} en la cola con nivel 0."
            ),
        )
    )

    while cola:
        actual = cola.popleft()
        orden_bfs.append(actual)

        estados.append(
            crear_estado(
                current=actual,
                discovered=descubiertos,
                processed=procesados,
                queue=cola,
                levels=niveles,
                tree_edges=aristas_arbol,
                message=(
                    f"Sale {actual} de la cola. "
                    "Ahora se examinan sus vecinos."
                ),
            )
        )

        # Ordenar hace que la ejecución sea determinista y fácil de seguir.
        for vecino in sorted(grafo.neighbors(actual)):
            if vecino in descubiertos:
                estados.append(
                    crear_estado(
                        current=actual,
                        discovered=descubiertos,
                        processed=procesados,
                        queue=cola,
                        levels=niveles,
                        tree_edges=aristas_arbol,
                        active_edge=(actual, vecino),
                        message=(
                            f"{vecino} ya había sido descubierto, "
                            "por lo que no se vuelve a insertar en la cola."
                        ),
                    )
                )
                continue

            descubiertos.add(vecino)
            padres[vecino] = actual
            niveles[vecino] = niveles[actual] + 1

            cola.append(vecino)
            aristas_arbol.append((actual, vecino))

            estados.append(
                crear_estado(
                    current=actual,
                    discovered=descubiertos,
                    processed=procesados,
                    queue=cola,
                    levels=niveles,
                    tree_edges=aristas_arbol,
                    active_edge=(actual, vecino),
                    message=(
                        f"Se descubre {vecino}: nivel {niveles[vecino]}. "
                        "Se añade al final de la cola."
                    ),
                )
            )

        procesados.add(actual)

        estados.append(
            crear_estado(
                current=None,
                discovered=descubiertos,
                processed=procesados,
                queue=cola,
                levels=niveles,
                tree_edges=aristas_arbol,
                message=(
                    f"{actual} queda procesado. "
                    f"La cola contiene {len(cola)} elemento(s)."
                ),
            )
        )

    estados.append(
        crear_estado(
            current=None,
            discovered=descubiertos,
            processed=procesados,
            queue=cola,
            levels=niveles,
            tree_edges=aristas_arbol,
            message=(
                "BFS ha terminado: la cola está vacía y todos los "
                "vértices alcanzables tienen asignado un nivel."
            ),
        )
    )

    return {
        "states": estados,
        "order": orden_bfs,
        "levels": niveles,
        "parents": padres,
        "tree_edges": aristas_arbol,
    }
```

El núcleo del algoritmo está en estas operaciones:

```python
actual = cola.popleft()
```

Extrae el primer vértice de la cola. Esto mantiene el comportamiento FIFO.

```python
for vecino in sorted(grafo.neighbors(actual)):
```

Examina todos los vecinos del vértice actual. La función `sorted()` no es necesaria para BFS, pero hace que el orden del ejemplo sea determinista y más sencillo de seguir.

```python
if vecino in descubiertos:
    continue
```

Evita visitar e introducir varias veces el mismo vértice. El nodo se marca como descubierto en el momento de introducirlo en la cola, no cuando sale de ella.

```python
niveles[vecino] = niveles[actual] + 1
```

Asigna al nuevo vértice un nivel igual al nivel de su padre más uno. En un grafo no ponderado, este nivel coincide con la distancia mínima desde el vértice inicial medida en número de aristas.

```python
cola.append(vecino)
```

Introduce el nuevo vértice al final de la cola.

```python
padres[vecino] = actual
aristas_arbol.append((actual, vecino))
```

Registra cómo fue descubierto cada vértice y construye el árbol BFS.

La función devuelve cinco resultados:

- todos los estados intermedios;
- el orden de procesamiento;
- el nivel de cada vértice;
- el padre de cada vértice;
- las aristas del árbol BFS.

> **Idea clave:**  
> BFS descubre los vértices por niveles porque siempre procesa primero los elementos que llevan más tiempo dentro de la cola.

---

### 3.1.23. Resultado visual previsto

La imagen final generada por el script se encuentra en:

- [Ver `01_busqueda_anchura_bfs.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/01_busqueda_anchura_bfs.png)

![Estado final de la búsqueda en anchura BFS](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/01_busqueda_anchura_bfs.png)

La imagen representa el estado final del recorrido iniciado en `A`.

En ella se pueden identificar cuatro niveles:

```text
Nivel 0: A
Nivel 1: B, C, D
Nivel 2: E, F, G, H, I, J
Nivel 3: K, L, M, N, O, P, Q, R, S, T
```

Los números situados sobre los vértices indican su distancia mínima desde `A` en número de aristas. Las aristas resaltadas forman el árbol BFS: muestran la conexión mediante la cual se descubrió por primera vez cada vértice.

La cola aparece vacía porque la imagen corresponde al final del algoritmo. Esto significa que ya no queda ningún vértice pendiente de procesar y que todos los vértices alcanzables han sido descubiertos y clasificados por nivel.

Las aristas laterales del grafo que no forman parte del árbol BFS continúan siendo visibles. Estas conexiones permiten observar que el grafo original puede contener más aristas que el árbol generado durante el recorrido.

> **Interpretación:**  
> El árbol BFS no sustituye al grafo original. Es una estructura derivada que conserva únicamente las aristas usadas para descubrir los vértices desde el nodo inicial.

---

### 3.1.24. Vídeo o demostración visual

[01_busqueda_anchura_bfs.webm](https://github.com/user-attachments/assets/7b972fbd-062b-404f-867d-d15a782bb83f)

El vídeo muestra la ejecución completa del algoritmo desde el estado inicial hasta el estado final.

Durante la animación se observa:

1. la introducción de `A` en la cola con nivel `0`;
2. la extracción del primer elemento de la cola;
3. el examen de los vecinos del vértice actual;
4. la aparición del nivel cuando un vértice es descubierto;
5. la inserción de nuevos vértices al final de la cola FIFO;
6. la detección de vértices que ya habían sido descubiertos;
7. la construcción progresiva del árbol BFS;
8. el cambio de estado de los nodos entre no descubiertos, descubiertos, actuales y procesados;
9. el vaciado final de la cola.

La cola situada en la parte inferior permite seguir directamente el comportamiento FIFO:

```text
el primer vértice que entra es el primero que sale
```

El recorrido no completa una rama antes de pasar a la siguiente. Primero procesa todos los vértices del nivel `1`, después los del nivel `2` y finalmente los del nivel `3`.

Al finalizar el vídeo:

- todos los vértices aparecen procesados;
- cada vértice tiene asignado su nivel;
- la cola está vacía;
- el árbol BFS queda completamente construido.

> **Idea visual principal:**  
> La animación muestra BFS como una expansión por ondas que se alejan progresivamente del vértice inicial.

### 3.1.25. Relación con Graph SLAM

BFS no es un algoritmo de optimización de Graph SLAM, pero sí es útil para entender ideas que aparecen indirectamente en sistemas de robótica y SLAM.

Por ejemplo:

| Concepto | Relación |
|---|---|
| Conectividad | Un pose graph debe estar conectado para que la optimización tenga sentido global |
| Componentes | Si un grafo tiene componentes separadas, pueden representar submapas no conectados |
| Exploración | BFS ayuda a entender expansión desde una pose o región inicial |
| Caminos | En grafos topológicos, BFS puede encontrar rutas simples entre lugares |
| Estructura de grafo | Refuerza la idea de recorrer nodos y aristas de forma sistemática |

En Graph SLAM, lo más importante no es recorrer el grafo con BFS, sino optimizarlo. Aun así, entender BFS ayuda a pensar en el grafo como una estructura que se puede explorar, analizar y descomponer.

---

### 3.1.26. Resumen del apartado

BFS es un algoritmo básico pero muy importante.

Ideas clave:

- BFS significa *Breadth-First Search*.
- Explora el grafo por niveles.
- Usa una cola FIFO.
- Empieza desde un nodo inicial.
- Visita primero los vecinos directos.
- Después visita los nodos a distancia 2, distancia 3, etc.
- Encuentra caminos mínimos en número de aristas en grafos no ponderados.
- No tiene en cuenta pesos.
- Es útil para conectividad, exploración, mapas discretos y navegación simple.
- Se implementa muy bien con listas de adyacencia.
- Es la base para entender recorridos más avanzados de grafos.

---

### 3.1.27. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | BFS usa nodos, aristas, vecinos y grados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | BFS permite analizar caminos y conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | BFS suele implementarse con listas de adyacencia |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs) | DFS es el recorrido complementario a BFS |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra) | Dijkstra extiende la idea de búsqueda a grafos ponderados |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-a-star) | A* usa heurística para buscar hacia un objetivo |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-2-grafos-para-navegacion) | BFS puede usarse en navegación no ponderada |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#6-2-pose-graph-slam) | La conectividad del grafo es importante en SLAM |

---

### 3.1.28. Posibles relaciones con otras disciplinas

| Disciplina | Relación con BFS |
|---|---|
| Robótica móvil | Búsqueda de rutas en mapas discretos sin pesos |
| ROS2 | Exploración de relaciones entre nodos, topics o tareas |
| Gazebo | Pruebas de navegación en mapas discretizados |
| OpenCV | Algunas tareas de segmentación o regiones conectadas se relacionan con recorridos tipo BFS |
| Control | Exploración de estados alcanzables en sistemas discretos |
| Inteligencia artificial | Búsqueda en espacios de estados |
| Videojuegos | Pathfinding simple en mapas con coste uniforme |
| Redes | Distancia mínima en número de saltos |
| N8N / Automatización | Exploración de flujos o dependencias por niveles |
| Graph SLAM | Análisis de conectividad del grafo y submapas |

---

### 3.1.29. Siguiente lectura recomendada

Después de estudiar BFS, la siguiente lectura natural es:

1. [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-2-busqueda-en-profundidad-dfs)  
   Para comparar la exploración por niveles con la exploración en profundidad.

2. [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)  
   Para pasar de grafos sin pesos a grafos ponderados.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#4-2-grafos-para-navegacion)  
   Para aplicar recorridos y caminos sobre mapas topológicos de robótica.

> Idea de continuidad:  
> BFS sirve para entender el primer tipo de recorrido sistemático sobre grafos. A partir de aquí, DFS, Dijkstra y A* amplían la idea de búsqueda hacia otros objetivos: profundidad, coste mínimo y búsqueda guiada por heurística.

<a id="3-2-busqueda-en-profundidad-dfs"></a>

## 3.2. Búsqueda en profundidad: DFS

La **búsqueda en profundidad**, conocida normalmente como **DFS** por sus siglas en inglés (*Depth-First Search*), es uno de los algoritmos fundamentales para recorrer grafos.

Su idea principal consiste en avanzar desde un vértice inicial por uno de sus caminos todo lo posible antes de retroceder y probar otra alternativa.

> DFS profundiza por una rama, llega hasta un punto donde no puede continuar y después retrocede hasta encontrar una rama todavía no explorada.

A diferencia de BFS, que expande el recorrido por niveles, DFS mantiene un **camino activo**. Mientras exista un vecino no visitado, continúa avanzando. Cuando el vértice actual ya no ofrece nuevas posibilidades, vuelve al vértice anterior.

DFS es especialmente importante porque sirve como base para:

- comprobar alcanzabilidad;
- encontrar componentes conexas;
- detectar ciclos;
- construir árboles y bosques de recorrido;
- realizar backtracking;
- ordenar tareas con dependencias;
- analizar laberintos y espacios de estados;
- estudiar la estructura interna de un grafo.

---

### 3.2.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    DFS["3.2. Búsqueda en profundidad: DFS"]

    SEC3 --> DFS

    DFS --> I["Idea intuitiva"]
    DFS --> P["Exploración profunda"]
    DFS --> S["Pila LIFO"]
    DFS --> B["Retroceso y backtracking"]
    DFS --> R["Aplicaciones en robótica"]
    DFS --> CODE["Código e imagen"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,DFS section;
    class I,P,S,B,R,CODE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click DFS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs" "Ir a 3.2. Búsqueda en profundidad: DFS"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#323-intuición-inicial" "Ir a 3.2.3. Intuición inicial"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#324-qué-significa-explorar-en-profundidad" "Ir a 3.2.4. Qué significa explorar en profundidad"
    click S "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#327-estructura-de-datos-principal-pila-lifo" "Ir a 3.2.7. Estructura de datos principal: pila LIFO"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3218-dfs-y-backtracking" "Ir a 3.2.18. DFS y backtracking"
    click R "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3223-aplicaciones-en-robótica" "Ir a 3.2.23. Aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3227-código-del-apartado" "Ir a 3.2.27. Código del apartado"
```

---

### 3.2.2. Objetivo del apartado

El objetivo de este apartado es entender cómo funciona DFS, por qué avanza hasta el fondo de una rama y cómo realiza el retroceso cuando ya no quedan vecinos sin visitar.

Al terminar este apartado deberías poder responder a preguntas como:

- ¿Qué significa explorar un grafo en profundidad?
- ¿Qué diferencia existe entre descubrir, procesar y finalizar un vértice?
- ¿Por qué DFS utiliza una pila o la pila de llamadas de la recursión?
- ¿Qué es el camino activo?
- ¿Cuándo se produce un retroceso?
- ¿Qué diferencia existe entre DFS recursivo e iterativo?
- ¿Cómo se construye un árbol DFS?
- ¿Cómo se usa DFS para detectar ciclos?
- ¿Qué relación existe entre DFS y el backtracking?
- ¿En qué problemas de robótica puede resultar útil?

Este apartado continúa directamente desde BFS. Ambos algoritmos recorren vértices y aristas, pero utilizan estrategias distintas para decidir qué nodo explorar a continuación.

---

### 3.2.3. Intuición inicial

Imagina un laberinto formado por pasillos y cruces.

Una estrategia posible consiste en:

1. elegir uno de los pasillos disponibles;
2. continuar por él mientras sea posible;
3. marcar los cruces ya visitados;
4. al llegar a un callejón sin salida, volver al último cruce con una alternativa pendiente;
5. tomar otra rama;
6. repetir hasta completar la exploración.

Esta es la intuición de DFS.

Si el recorrido comienza en `A`, puede producirse una secuencia como:

```text
A → B → E → K
```

Si `K` no tiene vecinos nuevos, DFS retrocede:

```text
K ← E
```

Después puede probar otra rama desde `E`:

```text
E → L
```

El recorrido alterna dos operaciones:

```text
Avanzar por una arista hacia un nodo nuevo
Retroceder cuando no quedan vecinos nuevos
```

> La característica más importante de DFS no es únicamente el orden de visita, sino el mantenimiento de una rama activa y el retroceso sobre ella.

---

### 3.2.4. Qué significa explorar en profundidad

Explorar en profundidad significa dar prioridad al último vértice descubierto que todavía tiene trabajo pendiente.

Supongamos el siguiente grafo:

```text
        A
      /   \
     B     C
    / \     \
   D   E     F
      /
     G
```

Si el orden de vecinos lleva primero hacia `B`, un recorrido DFS posible sería:

```text
A → B → D → E → G → C → F
```

Sin embargo, esta secuencia no muestra por sí sola todos los retrocesos. El comportamiento real sería más parecido a:

```text
A
A → B
A → B → D
D no tiene vecinos nuevos
A → B
A → B → E
A → B → E → G
G no tiene vecinos nuevos
A → B → E
A → B
A
A → C
A → C → F
```

DFS no salta directamente de `D` a `E`. Primero vuelve a `B`, porque `B` es el último punto del camino activo que todavía tiene una rama pendiente.

---

### 3.2.5. Descubrir, procesar y finalizar un vértice

En DFS conviene distinguir varios estados:

| Estado | Significado |
|---|---|
| No descubierto | El algoritmo todavía no ha llegado al vértice |
| Descubierto | El vértice ya forma parte del recorrido |
| Activo | Está dentro del camino o pila actual |
| Finalizado | Todos sus vecinos ya han sido examinados |

En una implementación sencilla puede bastar con un conjunto de visitados. Sin embargo, para comprender detección de ciclos, clasificación de aristas u ordenamiento topológico es útil distinguir entre un vértice descubierto y uno finalizado.

Una clasificación habitual mediante colores es:

```text
Blanco: no descubierto
Gris: descubierto y todavía activo
Negro: completamente finalizado
```

Esta clasificación permite interpretar el estado del recorrido:

- una arista hacia un nodo blanco descubre un nuevo vértice;
- una arista hacia un nodo gris puede indicar un ciclo;
- una arista hacia un nodo negro llega a una zona ya completada.

En grafos no dirigidos hay que tener en cuenta que la arista que vuelve directamente al padre no representa por sí sola un ciclo.

---

### 3.2.6. Camino activo y retroceso

Durante DFS existe un **camino activo** formado por los vértices descubiertos cuya exploración todavía no ha terminado.

Ejemplo:

```text
Pila o camino activo: [A, B, E, G]
```

Esto significa que:

- `A` condujo a `B`;
- `B` condujo a `E`;
- `E` condujo a `G`;
- `G` es el vértice actual.

Si `G` no tiene vecinos sin visitar, se elimina del camino activo:

```text
[A, B, E]
```

Este movimiento se denomina **retroceso**.

Si `E` tampoco tiene alternativas pendientes:

```text
[A, B]
```

El proceso continúa hasta encontrar un vértice con algún vecino no descubierto o hasta vaciar por completo la pila.

> Retroceder no significa borrar lo aprendido. El vértice continúa marcado como visitado; únicamente deja de estar activo.

---

### 3.2.7. Estructura de datos principal: pila LIFO

DFS utiliza conceptualmente una **pila**.

Una pila sigue la regla **LIFO**:

```text
Last In, First Out
```

Es decir:

```text
El último elemento que entra es el primero que sale.
```

Ejemplo:

```text
Pila inicial: [A]

Descubrir B:
[A, B]

Descubrir E:
[A, B, E]

Descubrir G:
[A, B, E, G]
```

Si `G` no puede avanzar, se retira:

```text
[A, B, E]
```

La pila conserva el camino desde el origen hasta el vértice actual. Por eso permite regresar exactamente al último punto donde puede quedar una decisión pendiente.

DFS puede usar esta pila de dos maneras:

1. **Pila explícita:** se crea una estructura de datos dentro del programa.
2. **Pila implícita:** se usa la pila de llamadas del lenguaje mediante recursión.

---

### 3.2.8. DFS recursivo

La versión recursiva expresa DFS de forma muy natural.

La idea general es:

```text
visitar un nodo
para cada vecino no visitado:
    ejecutar DFS desde ese vecino
```

Cada llamada recursiva profundiza un nivel más. Cuando una llamada termina, el programa regresa automáticamente a la llamada anterior.

Ejemplo conceptual:

```text
dfs(A)
    dfs(B)
        dfs(D)
        dfs(E)
            dfs(G)
    dfs(C)
        dfs(F)
```

La indentación representa la profundidad de la pila de llamadas.

#### Ventajas

- El código suele ser corto.
- Refleja directamente la definición del algoritmo.
- El retroceso se produce automáticamente al terminar una llamada.

#### Inconvenientes

- Una rama extremadamente profunda puede superar el límite de recursión.
- El contenido de la pila es menos visible para quien está aprendiendo.
- Puede ser más difícil pausar, animar o inspeccionar cada microestado.

En Python, la versión recursiva es apropiada para ejemplos pequeños o medianos, pero para grafos muy profundos suele preferirse una pila explícita.

---

### 3.2.9. DFS iterativo

La versión iterativa crea una pila de forma explícita.

Esquema básico:

```text
pila = [inicio]

mientras la pila no esté vacía:
    actual = sacar último elemento
    si actual no está visitado:
        marcar actual
        añadir sus vecinos pendientes
```

Esta versión permite controlar directamente:

- qué vértices entran en la pila;
- en qué orden se añaden;
- cuándo se extraen;
- qué camino queda pendiente;
- cómo se representa el retroceso.

Existe una diferencia importante entre una implementación iterativa muy sencilla y una implementación que imita exactamente el DFS recursivo.

Si se introducen todos los vecinos a la vez, la pila puede contener varias ramas pendientes. Para reproducir con precisión el camino activo y los retrocesos del DFS recursivo, se puede guardar en cada entrada de la pila información adicional, por ejemplo:

```text
(vértice, siguiente_vecino_a_examinar)
```

También se pueden usar iteradores de vecinos.

> Ambas implementaciones son DFS, pero el orden exacto puede cambiar según cómo se añadan los vecinos a la pila.

---

### 3.2.10. Ejemplo simple de DFS

Supongamos este grafo:

```text
        A
      /   \
     B     C
    / \     \
   D   E     F
```

Vecinos ordenados alfabéticamente:

```text
A: B, C
B: A, D, E
C: A, F
D: B
E: B
F: C
```

Un recorrido DFS desde `A` puede ser:

```text
A → B → D → E → C → F
```

El proceso con retrocesos sería:

```text
1. Descubrir A
2. Avanzar A → B
3. Avanzar B → D
4. D no tiene vecinos nuevos: retroceder D → B
5. Avanzar B → E
6. E no tiene vecinos nuevos: retroceder E → B
7. B queda completo: retroceder B → A
8. Avanzar A → C
9. Avanzar C → F
10. F queda completo
11. C queda completo
12. A queda completo
```

El orden exacto depende del orden de los vecinos. Si `C` apareciese antes que `B`, el recorrido comenzaría por la rama derecha.

---

### 3.2.11. Pseudocódigo de DFS recursivo

Una versión básica es:

```text
DFS(grafo, nodo):
    marcar nodo como visitado
    procesar nodo

    para cada vecino de nodo:
        si vecino no está visitado:
            guardar nodo como padre de vecino
            DFS(grafo, vecino)
```

Para recorrer todo un grafo que podría no ser conexo:

```text
crear conjunto de visitados

para cada nodo del grafo:
    si nodo no está visitado:
        DFS(grafo, nodo)
```

La segunda versión produce un **bosque DFS**, porque cada componente no visitada genera un árbol de recorrido nuevo.

---

### 3.2.12. Pseudocódigo de DFS iterativo

Una versión iterativa sencilla es:

```text
DFS_iterativo(grafo, inicio):
    crear pila con inicio
    crear conjunto de visitados

    mientras la pila no esté vacía:
        nodo = sacar último elemento de la pila

        si nodo ya está visitado:
            continuar

        marcar nodo como visitado
        procesar nodo

        para cada vecino de nodo:
            si vecino no está visitado:
                añadir vecino a la pila
```

Cuando se desea visitar primero el vecino alfabéticamente menor, normalmente se añaden los vecinos en orden inverso:

```text
para vecino en vecinos_ordenados_en_sentido_inverso:
    añadir vecino a la pila
```

Esto ocurre porque el último vecino introducido será el primero en salir.

Para mostrar visualmente el retroceso, puede ser mejor utilizar una pila de marcos:

```text
pila = [(inicio, iterador_de_vecinos)]

mientras pila no esté vacía:
    mirar marco superior

    si queda un vecino:
        examinarlo
        si es nuevo:
            añadir un nuevo marco
    si no quedan vecinos:
        retirar marco superior
```

Esta variante reproduce de forma explícita el comportamiento de la recursión.

---

### 3.2.13. DFS paso a paso

Consideremos este grafo:

```text
A ---- B ---- D
|      |
C ---- E
```

Vecinos:

```text
A: B, C
B: A, D, E
C: A, E
D: B
E: B, C
```

Si se empieza en `A` y se eligen los vecinos en orden alfabético:

| Paso | Acción | Camino activo | Resultado |
|---|---|---|---|
| 1 | Descubrir A | `[A]` | A queda activo |
| 2 | Avanzar A → B | `[A, B]` | B queda descubierto |
| 3 | Avanzar B → D | `[A, B, D]` | D queda descubierto |
| 4 | Finalizar D | `[A, B]` | Retroceso hasta B |
| 5 | Avanzar B → E | `[A, B, E]` | E queda descubierto |
| 6 | Avanzar E → C | `[A, B, E, C]` | C queda descubierto |
| 7 | Finalizar C | `[A, B, E]` | Retroceso hasta E |
| 8 | Finalizar E | `[A, B]` | Retroceso hasta B |
| 9 | Finalizar B | `[A]` | Retroceso hasta A |
| 10 | Finalizar A | `[]` | DFS termina |

Orden de descubrimiento:

```text
A → B → D → E → C
```

Orden de finalización:

```text
D → C → E → B → A
```

Estos dos órdenes son distintos.

El orden de descubrimiento indica cuándo entra cada vértice en el camino activo. El orden de finalización indica cuándo se han examinado todos sus vecinos y se produce el retroceso definitivo.

---

### 3.2.14. Árbol y bosque DFS

Cuando DFS descubre un vértice nuevo desde otro vértice, puede registrar esa arista como parte del **árbol DFS**.

En el ejemplo anterior:

```text
A descubre B
B descubre D
B descubre E
E descubre C
```

El árbol DFS sería:

```text
A
└── B
    ├── D
    └── E
        └── C
```

El grafo original contiene además la arista:

```text
A -- C
```

Pero esa arista no pertenece al árbol DFS porque `C` ya fue descubierto desde `E`.

Si el grafo no es conexo, iniciar DFS únicamente desde `A` no alcanzará todas las componentes. Para recorrer el grafo completo se inicia otra ejecución desde cada vértice todavía no visitado.

El resultado ya no es un único árbol, sino un **bosque DFS**:

```text
Bosque DFS = conjunto de árboles DFS
```

Cada árbol corresponde a una región alcanzable desde una nueva raíz.

---

### 3.2.15. Clasificación de aristas durante DFS

En grafos dirigidos, DFS permite clasificar las aristas según el estado de los vértices cuando se examinan:

| Tipo de arista | Significado |
|---|---|
| Arista de árbol | Descubre un vértice nuevo |
| Arista de retroceso | Apunta hacia un antecesor todavía activo |
| Arista de avance | Apunta hacia un descendiente ya descubierto |
| Arista cruzada | Conecta ramas o zonas ya procesadas |

Las aristas de retroceso son especialmente importantes:

```text
vértice actual → antecesor activo
```

Su presencia indica un ciclo dirigido.

En un grafo no dirigido, la clasificación es más sencilla:

- aristas de árbol;
- aristas que conectan con un vértice ya visitado.

Sin embargo, la arista que conecta un nodo con su padre debe ignorarse al buscar ciclos, porque representa la misma conexión no dirigida usada para llegar al nodo.

---

### 3.2.16. Detección de ciclos con DFS

DFS es una herramienta clásica para detectar ciclos.

#### En un grafo no dirigido

Al explorar desde `actual` hacia `vecino`:

- si `vecino` no está visitado, se continúa DFS;
- si `vecino` ya está visitado y no es el padre de `actual`, existe un ciclo.

Pseudocódigo conceptual:

```text
si vecino no visitado:
    DFS(vecino, padre=actual)
si vecino visitado y vecino != padre:
    se ha encontrado un ciclo
```

Ejemplo:

```text
A ---- B
|      |
D ---- C
```

Si DFS recorre:

```text
A → B → C → D
```

desde `D` encuentra la arista `D -- A`. Como `A` ya está visitado y no es el padre de `D`, se detecta el ciclo:

```text
A → B → C → D → A
```

#### En un grafo dirigido

Se usan los estados blanco, gris y negro.

Si se encuentra una arista hacia un vértice gris, ese vértice sigue dentro de la pila activa. Por tanto, existe una arista de retroceso y un ciclo dirigido.

---

### 3.2.17. Componentes conexas y alcanzabilidad

DFS permite averiguar qué vértices son alcanzables desde un origen.

Si se ejecuta DFS desde `A`, el conjunto de visitados al terminar contiene exactamente la componente conexa de `A` en un grafo no dirigido.

Ejemplo:

```text
A -- B -- C       D -- E       F
```

DFS desde `A` visita:

```text
{A, B, C}
```

DFS desde `D` visita:

```text
{D, E}
```

DFS desde `F` visita:

```text
{F}
```

Para encontrar todas las componentes:

```text
para cada nodo:
    si no está visitado:
        iniciar DFS
        guardar los nodos alcanzados como una componente
```

En grafos dirigidos, la alcanzabilidad depende del sentido de las aristas. DFS es también una pieza fundamental de algoritmos más avanzados para calcular componentes fuertemente conexas, como Kosaraju o Tarjan.

---

### 3.2.18. DFS y backtracking

El **backtracking** es una estrategia de resolución de problemas basada en:

1. elegir una opción;
2. avanzar;
3. comprobar si la elección conduce a una solución válida;
4. retroceder si no funciona;
5. probar otra opción.

DFS proporciona la estructura natural para explorar ese árbol de decisiones.

Ejemplos:

- resolver un laberinto;
- colocar piezas sin conflictos;
- buscar combinaciones;
- planificar una secuencia de acciones;
- explorar configuraciones de un robot;
- resolver rompecabezas;
- probar asignaciones de variables.

Ejemplo conceptual:

```text
Estado actual
├── Decisión 1
│   ├── Decisión 1.1
│   └── Decisión 1.2
└── Decisión 2
```

DFS prueba primero una rama completa:

```text
Estado → Decisión 1 → Decisión 1.1
```

Si esa rama no es válida, retrocede y prueba:

```text
Estado → Decisión 1 → Decisión 1.2
```

> DFS describe el orden de exploración; el backtracking añade reglas para descartar ramas que no pueden conducir a una solución.

---

### 3.2.19. DFS, DAGs y ordenamiento topológico

En un **grafo dirigido acíclico**, o DAG, DFS puede utilizarse para obtener un ordenamiento topológico.

La idea es registrar cada vértice cuando finaliza, no cuando se descubre.

Ejemplo de dependencias:

```text
Diseñar → Implementar → Probar → Desplegar
```

Un vértice solo se finaliza cuando todas las tareas que dependen de él dentro de la exploración ya han sido tratadas.

Si se guardan los vértices por orden de finalización y después se invierte la lista, se obtiene un orden topológico válido.

Esquema:

```text
al finalizar nodo:
    añadir nodo a una lista

orden_topológico = invertir(lista)
```

Esto funciona únicamente si el grafo dirigido no contiene ciclos.

La relación se estudiará con más detalle en:

- [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)

---

### 3.2.20. Complejidad computacional

Con una lista de adyacencia, la complejidad temporal de DFS es:

```text
O(V + E)
```

Donde:

- `V` es el número de vértices;
- `E` es el número de aristas.

La razón es:

- cada vértice se descubre como máximo una vez;
- cada lista de vecinos se examina una vez;
- cada arista se considera un número constante de veces.

La memoria adicional suele ser:

```text
O(V)
```

porque se almacenan:

- el conjunto de visitados;
- la pila explícita o la pila de recursión;
- opcionalmente padres, tiempos y estados.

En el peor caso, un grafo con forma de cadena puede producir una profundidad de:

```text
V
```

Por eso la versión recursiva puede ser problemática en grafos extremadamente profundos.

Si se usa una matriz de adyacencia, revisar los posibles vecinos de cada nodo puede llevar a una complejidad:

```text
O(V²)
```

---

### 3.2.21. Relación con listas de adyacencia

DFS necesita realizar repetidamente esta operación:

```text
obtener los vecinos del vértice actual
```

La lista de adyacencia permite hacerlo de forma directa.

Ejemplo:

```text
A: B, C
B: A, D, E
C: A, F
D: B
E: B
F: C
```

Cuando DFS está en `B`, puede consultar únicamente:

```text
A, D, E
```

No necesita recorrer todas las posibles parejas de vértices.

Además, el orden dentro de la lista de adyacencia influye en el recorrido.

Por ejemplo:

```text
A: B, C
```

puede llevar primero a `B`.

Mientras que:

```text
A: C, B
```

puede llevar primero a `C`.

Esto conecta directamente con:

- [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador)

---

### 3.2.22. Aplicaciones generales de DFS

DFS aparece en numerosos problemas:

| Aplicación | Uso de DFS |
|---|---|
| Alcanzabilidad | Comprueba qué nodos se pueden alcanzar desde un origen |
| Componentes conexas | Separa un grafo no dirigido en regiones conectadas |
| Detección de ciclos | Identifica aristas que regresan a una zona activa |
| Árboles de recorrido | Registra padres y relaciones de descubrimiento |
| Backtracking | Explora decisiones y retrocede ante ramas inválidas |
| Ordenamiento topológico | Ordena dependencias en un DAG |
| Componentes fuertemente conexas | Forma parte de algoritmos como Tarjan y Kosaraju |
| Laberintos | Explora rutas completas hasta encontrar una salida |
| Análisis de dependencias | Sigue cadenas profundas de relaciones |
| Espacios de estados | Explora secuencias de acciones posibles |

La característica común es que interesa estudiar una rama completa o la estructura profunda del problema antes de explorar alternativas cercanas.

---

### 3.2.23. Aplicaciones en robótica

DFS puede aplicarse en robótica cuando interesa explorar posibilidades completas, analizar conectividad o realizar búsquedas con retroceso.

| Problema robótico | Posible uso de DFS |
|---|---|
| Exploración de un mapa topológico | Recorrer una rama de lugares antes de regresar |
| Detección de zonas alcanzables | Comprobar qué regiones pertenecen a la misma componente |
| Exploración de estados | Probar secuencias de acciones |
| Planificación simbólica | Profundizar en una secuencia de tareas |
| Backtracking | Deshacer decisiones que conducen a estados inválidos |
| Inspección de estructuras | Recorrer jerarquías, árboles o dependencias |
| Análisis de ciclos | Detectar bucles en grafos de estados o tareas |
| Manipulación | Explorar secuencias discretas de acciones y restricciones |

Ejemplo de mapa topológico:

```text
Entrada
├── Pasillo izquierdo
│   ├── Laboratorio
│   └── Almacén
└── Pasillo derecho
    ├── Oficina
    └── Taller
```

DFS puede explorar completamente el pasillo izquierdo antes de regresar a `Entrada` y continuar por el pasillo derecho.

En navegación métrica, DFS no suele ser el algoritmo principal para encontrar rutas óptimas. Su valor aparece más en exploración estructural, análisis de componentes, árboles de decisión y planificación discreta.

---

### 3.2.24. DFS frente a BFS

DFS y BFS recorren el mismo tipo de estructura, pero eligen de forma distinta el siguiente vértice.

| Característica | BFS | DFS |
|---|---|---|
| Estrategia | Explora por niveles | Explora una rama hasta el fondo |
| Estructura | Cola FIFO | Pila LIFO o recursión |
| Camino activo | No es el elemento principal | Es fundamental |
| Retroceso | No se representa como operación central | Es una operación esencial |
| Camino mínimo sin pesos | Sí | No necesariamente |
| Detección de ciclos | Posible | Muy natural |
| Backtracking | No es su uso habitual | Relación directa |
| Ordenamiento topológico | No es el método clásico | Sí, mediante finalizaciones |
| Memoria | Puede crecer con la anchura | Puede crecer con la profundidad |
| Uso visual | Expansión por ondas | Descenso y retroceso |

Sobre el mismo grafo, BFS y DFS pueden generar árboles de recorrido muy diferentes.

BFS intenta mantener los vértices cerca de la raíz en niveles.

DFS puede producir ramas largas incluso cuando existen conexiones más cortas.

> Ninguno es universalmente mejor. La estrategia adecuada depende del objetivo.

---

### 3.2.25. Limitaciones de DFS

DFS es muy útil, pero tiene limitaciones:

| Limitación | Explicación |
|---|---|
| No garantiza el camino más corto | Puede encontrar primero una ruta muy larga |
| Depende del orden de vecinos | Un orden distinto puede cambiar completamente el recorrido |
| Puede profundizar en una rama poco útil | No prioriza cercanía al objetivo |
| La recursión puede desbordarse | Una profundidad extrema puede superar la pila de llamadas |
| No utiliza pesos | No minimiza coste acumulado |
| No utiliza heurística | No sabe qué rama parece acercarse al objetivo |
| Puede ser difícil de animar | Hay que representar tanto avances como retrocesos |
| En grafos infinitos requiere cuidado | Podría profundizar indefinidamente si no hay límites |

En un grafo finito y con un conjunto de visitados correctamente gestionado, DFS termina. En espacios de estados muy grandes o potencialmente infinitos puede ser necesario imponer una profundidad máxima.

---

### 3.2.26. Errores comunes

| Error | Consecuencia |
|---|---|
| No marcar vértices visitados | Puede provocar un bucle infinito en grafos con ciclos |
| Marcar demasiado tarde | El mismo vértice puede añadirse varias veces |
| Confundir una pila con una cola | El algoritmo pasa a comportarse como BFS |
| No considerar el orden de vecinos | El recorrido obtenido puede no coincidir con el esperado |
| Pensar que DFS encuentra caminos mínimos | La primera solución puede ser mucho más larga |
| Ignorar el padre en un grafo no dirigido | Puede detectarse falsamente un ciclo |
| Usar recursión en grafos muy profundos | Puede aparecer un error por límite de recursión |
| Confundir descubrimiento con finalización | Dificulta detectar ciclos y entender retrocesos |
| No recorrer raíces adicionales | En un grafo no conexo quedarían componentes sin visitar |
| Modificar la pila sin copiarla al animar | Todos los fotogramas pueden mostrar el mismo estado final |

Una regla práctica:

> Un nodo debe quedar marcado como descubierto antes de explorar recursivamente sus vecinos o antes de permitir que vuelva a añadirse a la pila.

---

### 3.2.27. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `02_busqueda_profundidad_dfs.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/02_busqueda_profundidad_dfs.py)

El script está guardado en:

```text
Grafos/03_algoritmos/02_busqueda_profundidad_dfs.py
```

El ejemplo ejecuta DFS de forma recursiva y registra los estados intermedios necesarios para estudiar:

- el orden de descubrimiento;
- el orden de finalización;
- la profundidad de cada vértice;
- el camino activo;
- los padres del árbol DFS;
- las aristas del árbol de recorrido;
- las aristas que permiten identificar ciclos;
- los avances y retrocesos del algoritmo.

En este apartado solo se muestra el código que calcula DFS y prepara sus resultados. La representación visual se realiza por separado.

#### Normalización de aristas no dirigidas

Como el ejemplo utiliza un grafo no dirigido, las aristas `(A, B)` y `(B, A)` representan la misma conexión.

```python
def normalizar_arista(origen, destino):
    """
    Normaliza una arista de un grafo no dirigido.
    """

    return frozenset((origen, destino))
```

El uso de `frozenset` permite comparar una arista sin depender del orden de sus extremos.

Por ejemplo:

```python
normalizar_arista("A", "B") == normalizar_arista("B", "A")
```

produce:

```text
True
```

Esto evita clasificar dos veces una misma arista cuando DFS la examina desde ambos vértices.

#### Registro de un estado de DFS

La función `crear_estado_dfs()` guarda una copia del estado actual del algoritmo:

```python
def crear_estado_dfs(
    current,
    discovered,
    finished,
    stack,
    depths,
    discovery_times,
    finish_times,
    tree_edges,
    cycle_edges,
    message,
    active_edge=None,
    edge_kind=None,
):
    """
    Crea una copia independiente del estado actual de DFS.

    Las copias evitan que los estados antiguos cambien cuando el algoritmo
    modifica sus conjuntos, listas y diccionarios.
    """

    return {
        "current": current,
        "discovered": set(discovered),
        "finished": set(finished),
        "stack": list(stack),
        "depths": dict(depths),
        "discovery_times": dict(discovery_times),
        "finish_times": dict(finish_times),
        "tree_edges": list(tree_edges),
        "cycle_edges": list(cycle_edges),
        "active_edge": active_edge,
        "edge_kind": edge_kind,
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `current` | Vértice considerado en el paso actual |
| `discovered` | Vértices descubiertos |
| `finished` | Vértices completamente finalizados |
| `stack` | Pila de llamadas o camino activo |
| `depths` | Profundidad de cada vértice en el árbol DFS |
| `discovery_times` | Tiempo en el que se descubre cada vértice |
| `finish_times` | Tiempo en el que termina su exploración |
| `tree_edges` | Aristas utilizadas para descubrir vértices |
| `cycle_edges` | Aristas asociadas a ciclos |
| `active_edge` | Arista examinada en el paso actual |
| `edge_kind` | Tipo de operación realizada sobre la arista |
| `message` | Explicación breve del estado |

Las estructuras se copian expresamente. Si se guardasen directamente las referencias originales, todos los estados podrían terminar mostrando únicamente la situación final del algoritmo.

#### Ejecución de DFS paso a paso

La función principal es `ejecutar_dfs_por_pasos()`:

```python
def ejecutar_dfs_por_pasos(grafo, vertice_inicial):
    """
    Ejecuta DFS de forma recursiva y registra todos sus estados.

    La pila de llamadas se representa explícitamente mediante
    ``camino_activo``. Cada vez que se descubre un vértice:

    - se añade al final de la pila,
    - se registra su profundidad,
    - se asigna un tiempo de descubrimiento.

    Cuando todos sus vecinos ya han sido examinados:

    - se asigna un tiempo de finalización,
    - se elimina de la pila,
    - se produce el retroceso hacia su padre.

    El orden de los vecinos se fija alfabéticamente para que la ejecución
    sea determinista y fácil de comparar.
    """

    if vertice_inicial not in grafo:
        raise ValueError(
            f"El vértice inicial {vertice_inicial!r} no existe en el grafo."
        )

    descubiertos = set()
    finalizados = set()
    camino_activo = []

    profundidades = {}
    padres = {}

    tiempos_descubrimiento = {}
    tiempos_finalizacion = {}

    aristas_arbol = []
    aristas_ciclo = []

    aristas_no_arbol_clasificadas = set()

    orden_descubrimiento = []
    orden_finalizacion = []
    estados = []

    reloj = 0

    def guardar_estado(
        actual,
        mensaje,
        arista_activa=None,
        tipo_arista=None,
    ):
        estados.append(
            crear_estado_dfs(
                current=actual,
                discovered=descubiertos,
                finished=finalizados,
                stack=camino_activo,
                depths=profundidades,
                discovery_times=tiempos_descubrimiento,
                finish_times=tiempos_finalizacion,
                tree_edges=aristas_arbol,
                cycle_edges=aristas_ciclo,
                active_edge=arista_activa,
                edge_kind=tipo_arista,
                message=mensaje,
            )
        )

    def visitar(actual, padre, profundidad):
        nonlocal reloj

        descubiertos.add(actual)
        camino_activo.append(actual)

        padres[actual] = padre
        profundidades[actual] = profundidad

        reloj += 1
        tiempos_descubrimiento[actual] = reloj
        orden_descubrimiento.append(actual)

        guardar_estado(
            actual=actual,
            mensaje=(
                f"Se descubre {actual}: profundidad {profundidad}, "
                f"tiempo de descubrimiento {reloj}."
            ),
        )

        for vecino in sorted(grafo.neighbors(actual)):
            # En un grafo no dirigido, la conexión directa con el padre
            # no debe interpretarse como un ciclo.
            if vecino == padre:
                continue

            arista_normalizada = normalizar_arista(actual, vecino)

            if vecino not in descubiertos:
                aristas_arbol.append((actual, vecino))

                guardar_estado(
                    actual=actual,
                    arista_activa=(actual, vecino),
                    tipo_arista="tree",
                    mensaje=(
                        f"{vecino} no estaba descubierto. "
                        f"DFS avanza desde {actual} hacia {vecino}."
                    ),
                )

                visitar(
                    actual=vecino,
                    padre=actual,
                    profundidad=profundidad + 1,
                )

                # El retroceso ya queda registrado dentro de la llamada hija.
                continue

            # Evita clasificar dos veces una misma arista no dirigida.
            if (
                arista_normalizada
                in aristas_no_arbol_clasificadas
            ):
                continue

            aristas_no_arbol_clasificadas.add(arista_normalizada)

            if vecino in camino_activo:
                aristas_ciclo.append((actual, vecino))

                guardar_estado(
                    actual=actual,
                    arista_activa=(actual, vecino),
                    tipo_arista="cycle",
                    mensaje=(
                        f"La arista {actual}-{vecino} llega a un antecesor "
                        "que todavía está activo: se identifica un ciclo."
                    ),
                )
            else:
                guardar_estado(
                    actual=actual,
                    arista_activa=(actual, vecino),
                    tipo_arista="visited",
                    mensaje=(
                        f"{vecino} ya había finalizado. "
                        "La arista no pertenece al árbol DFS."
                    ),
                )

        reloj += 1
        tiempos_finalizacion[actual] = reloj
        finalizados.add(actual)
        orden_finalizacion.append(actual)

        guardar_estado(
            actual=actual,
            mensaje=(
                f"{actual} queda finalizado en el tiempo {reloj}: "
                "ya no tiene vecinos pendientes."
            ),
        )

        camino_activo.pop()

        if padre is not None:
            guardar_estado(
                actual=padre,
                arista_activa=(actual, padre),
                tipo_arista="backtrack",
                mensaje=(
                    f"Retroceso desde {actual} hasta {padre}. "
                    f"La cima de la pila vuelve a ser {padre}."
                ),
            )

    padres[vertice_inicial] = None

    # Estado inicial: la pila todavía está vacía.
    guardar_estado(
        actual=None,
        mensaje=(
            f"DFS comenzará en {vertice_inicial}. "
            "La pila está inicialmente vacía."
        ),
    )

    visitar(
        actual=vertice_inicial,
        padre=None,
        profundidad=0,
    )

    guardar_estado(
        actual=None,
        mensaje=(
            "DFS ha terminado: la pila está vacía y todos los vértices "
            "alcanzables han sido finalizados."
        ),
    )

    return {
        "states": estados,
        "discovery_order": orden_descubrimiento,
        "finish_order": orden_finalizacion,
        "depths": profundidades,
        "parents": padres,
        "discovery_times": tiempos_descubrimiento,
        "finish_times": tiempos_finalizacion,
        "tree_edges": aristas_arbol,
        "cycle_edges": aristas_ciclo,
    }
```

La función interna `visitar()` contiene el comportamiento principal de DFS.

Cuando se entra en un vértice:

```python
descubiertos.add(actual)
camino_activo.append(actual)
```

el vértice queda marcado como descubierto y se añade a la cima de la pila.

A continuación se registran su padre, su profundidad y su tiempo de descubrimiento:

```python
padres[actual] = padre
profundidades[actual] = profundidad

reloj += 1
tiempos_descubrimiento[actual] = reloj
```

Los vecinos se examinan en orden alfabético:

```python
for vecino in sorted(grafo.neighbors(actual)):
```

Este orden no forma parte obligatoria de DFS, pero hace que la ejecución sea determinista.

Cuando aparece un vecino nuevo, se incorpora la arista al árbol DFS y se realiza una llamada recursiva:

```python
if vecino not in descubiertos:
    aristas_arbol.append((actual, vecino))

    visitar(
        actual=vecino,
        padre=actual,
        profundidad=profundidad + 1,
    )
```

La llamada recursiva hace que el algoritmo continúe profundizando por esa rama antes de examinar otra alternativa del vértice actual.

Cuando una arista conduce a un antecesor que todavía pertenece al camino activo:

```python
if vecino in camino_activo:
    aristas_ciclo.append((actual, vecino))
```

se identifica una conexión que forma parte de un ciclo.

Cuando ya no quedan vecinos pendientes, el vértice se finaliza:

```python
reloj += 1
tiempos_finalizacion[actual] = reloj
finalizados.add(actual)
orden_finalizacion.append(actual)
```

Después se elimina de la pila:

```python
camino_activo.pop()
```

y la ejecución regresa a su padre. Este es el retroceso característico de DFS.

La función devuelve:

- los estados necesarios para estudiar la ejecución paso a paso;
- el orden de descubrimiento;
- el orden de finalización;
- la profundidad de cada vértice;
- los padres del árbol DFS;
- los tiempos de descubrimiento y finalización;
- las aristas del árbol DFS;
- las aristas asociadas a ciclos.

> **Idea clave:**  
> DFS no se limita a producir un orden de visita. También genera una estructura de padres, profundidades, tiempos y retrocesos que describe cómo se exploró el grafo.

---

### 3.2.28. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `02_busqueda_profundidad_dfs.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/02_busqueda_profundidad_dfs.png)

![Estado final de la búsqueda en profundidad DFS](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/02_busqueda_profundidad_dfs.png)

La imagen representa el estado final de DFS iniciado en `A`.

Los veinte vértices aparecen descubiertos y finalizados. Sobre cada uno se muestra una etiqueta con el formato:

```text
p<profundidad> · <descubrimiento>/<finalización>
```

Por ejemplo:

```text
p3 · 4/5
```

indica que el vértice se encuentra a profundidad `3` dentro del árbol DFS, fue descubierto en el instante `4` y terminó de procesarse en el instante `5`.

Las aristas verdes forman el árbol DFS. Son las conexiones utilizadas para descubrir por primera vez cada vértice.

Las aristas moradas son conexiones del grafo original que no pertenecen al árbol DFS y que permiten identificar ciclos durante el recorrido.

La profundidad alcanzada por algunos vértices es considerablemente mayor que su distancia mínima respecto a `A`. Esto muestra una diferencia importante respecto a BFS: DFS profundiza por una rama y no intenta organizar el grafo por distancias mínimas.

En la parte inferior aparece:

```text
Pila vacía
```

porque la imagen corresponde al final del algoritmo. Todos los vértices alcanzables han sido finalizados y ya no queda ninguna llamada activa.

> **Interpretación:**  
> La imagen final conserva el resultado estructural de DFS, pero los avances y retrocesos solo se comprenden completamente observando la animación.

---

### 3.2.29. Vídeo o demostración visual

[02_busqueda_profundidad_dfs.webm](https://github.com/user-attachments/assets/2b48b640-3365-4005-b5de-540e99830b17)

El vídeo muestra la ejecución completa del algoritmo desde la pila vacía inicial hasta la finalización de todos los vértices.

Durante la animación se observa:

1. el descubrimiento del vértice inicial `A`;
2. la incorporación de `A` a la pila LIFO;
3. el avance hacia el primer vecino no descubierto;
4. el crecimiento progresivo del camino activo;
5. la asignación de una profundidad y un tiempo de descubrimiento;
6. la incorporación de aristas al árbol DFS;
7. la detección de conexiones hacia vértices ya descubiertos;
8. la identificación de aristas relacionadas con ciclos;
9. la finalización de los vértices sin vecinos pendientes;
10. el retroceso hacia el padre anterior;
11. la exploración de nuevas ramas;
12. el vaciado final de la pila.

La pila situada en la parte inferior representa el camino activo:

```text
Base → raíz del recorrido
Cima → vértice actual
```

Cuando DFS avanza, la pila crece por la derecha. Cuando llega a un vértice sin alternativas, ese vértice finaliza, sale de la pila y el algoritmo retrocede.

Los cambios de color permiten distinguir:

- vértices todavía no descubiertos;
- vértices activos dentro de la pila;
- el vértice actual;
- vértices ya finalizados;
- aristas del árbol DFS;
- aristas asociadas a ciclos.

Los tiempos de descubrimiento aparecen cuando se alcanza por primera vez cada vértice. Los tiempos de finalización aparecen cuando todos sus vecinos han sido examinados.

Al finalizar el vídeo:

- los veinte vértices están descubiertos;
- los veinte vértices están finalizados;
- la pila está vacía;
- el árbol DFS está completo;
- las aristas de ciclo permanecen diferenciadas;
- cada vértice conserva su profundidad y sus tiempos.

> **Idea visual principal:**  
> La animación permite ver DFS como una sucesión de descensos y retrocesos: el algoritmo profundiza por una rama, vuelve sobre sus pasos y continúa desde la última decisión pendiente.

### 3.2.30. Relación con Graph SLAM

DFS no optimiza un grafo de poses, pero puede ayudar a analizar su estructura.

| Concepto | Relación posible |
|---|---|
| Conectividad | Permite comprobar qué poses pertenecen a una misma componente |
| Submapas | Puede recorrer completamente un subgrafo conectado |
| Ciclos | Ayuda a identificar ciclos estructurales del grafo |
| Árbol de recorrido | Produce una estructura base para inspeccionar relaciones |
| Alcanzabilidad | Comprueba si existe conexión entre regiones del pose graph |
| Diagnóstico | Puede localizar componentes aisladas por errores de asociación o comunicación |
| Multi-robot | Puede analizar qué subgrafos de robots están conectados mediante observaciones comunes |

En Graph SLAM, un ciclo estructural no es necesariamente un error. Los cierres de bucle crean ciclos útiles porque añaden restricciones entre poses que ya estaban conectadas por la odometría.

DFS puede detectar que existe ese ciclo, pero no decide si la medición es correcta ni corrige las poses. Esa tarea pertenece a la optimización del grafo.

> DFS analiza la topología; Graph SLAM optimiza las variables y restricciones numéricas asociadas a esa topología.

---

### 3.2.31. Resumen del apartado

Ideas principales:

- DFS significa *Depth-First Search*.
- Explora una rama todo lo posible antes de probar otra.
- Utiliza una pila LIFO o la pila de llamadas de la recursión.
- Mantiene un camino activo.
- Retrocede cuando el vértice actual no tiene vecinos nuevos.
- Puede implementarse de forma recursiva o iterativa.
- El orden depende de cómo estén organizados los vecinos.
- No garantiza caminos mínimos.
- Construye un árbol DFS o un bosque DFS.
- Permite distinguir descubrimiento y finalización.
- Es muy útil para detectar ciclos.
- Sirve para encontrar componentes y analizar alcanzabilidad.
- Está estrechamente relacionado con el backtracking.
- Forma parte de algoritmos de ordenamiento topológico y componentes fuertemente conexas.
- Su complejidad con listas de adyacencia es `O(V + E)`.

---

### 3.2.32. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | DFS trabaja con vértices, aristas, vecinos y grados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | DFS permite construir árboles de recorrido, detectar ciclos y analizar conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | DFS se implementa normalmente sobre listas de adyacencia |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS es el recorrido complementario que explora por niveles |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas) | DFS también puede encontrar componentes conexas |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | DFS permite ordenar un DAG mediante tiempos de finalización |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | DFS puede explorar mapas topológicos, aunque no garantiza rutas mínimas |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#44-grafos-para-planificación-de-tareas) | DFS aparece en dependencias, DAGs y búsqueda de secuencias |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Puede analizar conectividad y ciclos del grafo de poses |
| [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#63-loop-closure-o-cierre-de-bucle) | Un cierre de bucle añade una arista que crea un ciclo estructural |

---

### 3.2.33. Posibles relaciones con otras disciplinas

| Disciplina | Relación con DFS |
|---|---|
| Robótica móvil | Exploración estructural de mapas y estados |
| Inteligencia artificial | Búsqueda en espacios de estados |
| Planificación | Exploración profunda de secuencias de acciones |
| Videojuegos | Laberintos, árboles de decisiones y generación procedural |
| Compiladores | Análisis de dependencias y ciclos |
| Sistemas operativos | Recorrido de jerarquías y dependencias |
| Redes | Alcanzabilidad y detección de componentes |
| Ciberseguridad | Exploración de rutas de acceso y dependencias |
| OpenCV | Recorrido de regiones conectadas o estructuras jerárquicas |
| ROS2 | Análisis conceptual de grafos de nodos y dependencias |
| Automatización | Exploración de flujos con ramas y retrocesos |
| Matemática discreta | Árboles, ciclos, DAGs y componentes |
| Graph SLAM | Inspección topológica de pose graphs y submapas |

---

### 3.2.34. Siguiente lectura recomendada

Después de estudiar DFS, las siguientes lecturas recomendadas son:

1. [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra)  
   Para pasar de recorridos generales a la búsqueda de caminos de coste mínimo en grafos ponderados.

2. [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas)  
   Para comparar DFS con otra estructura utilizada para gestionar componentes y conjuntos disjuntos.

3. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para profundizar en una de las aplicaciones más importantes de DFS.

4. [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#44-grafos-para-planificación-de-tareas)  
   Para aplicar dependencias, DAGs y exploración de estados a problemas de planificación.

> **Idea de continuidad:**  
> BFS y DFS enseñan dos formas fundamentales de recorrer un grafo. Dijkstra y A* añadirán después el coste y la dirección hacia un objetivo, mientras que los DAGs, las componentes y el backtracking aprovecharán la estructura profunda descubierta por DFS.

<a id="3-3-caminos-minimos-con-dijkstra"></a>

## 3.3. Caminos mínimos con Dijkstra

El **algoritmo de Dijkstra** permite encontrar caminos de coste mínimo desde un vértice de origen hasta los demás vértices de un grafo ponderado, siempre que los pesos de las aristas no sean negativos.

En un grafo no ponderado, un camino puede considerarse corto cuando utiliza pocas aristas. En un grafo ponderado, el número de aristas deja de ser suficiente: cada conexión puede representar una distancia, un tiempo, un consumo de energía, un riesgo o cualquier otro coste.

Por ejemplo, dos rutas pueden tener estas características:

```text
Ruta 1: 3 aristas y coste total 18
Ruta 2: 5 aristas y coste total 11
```

Aunque la segunda ruta contiene más pasos, es la ruta de menor coste.

Dijkstra resuelve precisamente este tipo de problemas.

> **Idea principal:**  
> Dijkstra no busca el camino con menos aristas, sino el camino cuya suma de pesos es mínima.

El algoritmo mantiene una estimación de la mejor distancia conocida hacia cada vértice. En cada iteración selecciona el vértice pendiente con menor distancia provisional y utiliza sus aristas para intentar mejorar las distancias de sus vecinos.

---

### 3.3.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    DIJ["3.3. Caminos mínimos con Dijkstra"]

    SEC3 --> DIJ

    DIJ --> I["Intuición del algoritmo"]
    DIJ --> R["Relajación de aristas"]
    DIJ --> Q["Cola de prioridad"]
    DIJ --> P["Ejemplo paso a paso"]
    DIJ --> ROB["Aplicaciones en robótica"]
    DIJ --> CODE["Código e imagen"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,DIJ section;
    class I,R,Q,P,ROB,CODE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click DIJ "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra" "Ir a 3.3. Caminos mínimos con Dijkstra"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#336-intuición-del-algoritmo" "Ir a 3.3.6. Intuición del algoritmo"
    click R "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3311-relajación-de-aristas" "Ir a 3.3.11. Relajación de aristas"
    click Q "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3310-cola-de-prioridad" "Ir a 3.3.10. Cola de prioridad"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3313-ejemplo-paso-a-paso" "Ir a 3.3.13. Ejemplo paso a paso"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3325-aplicaciones-en-robótica" "Ir a 3.3.25. Aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3327-código-del-apartado" "Ir a 3.3.27. Código del apartado"
```

---

### 3.3.2. Objetivo del apartado

El objetivo de este apartado es entender cómo Dijkstra calcula rutas de coste mínimo en grafos ponderados con pesos no negativos.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué diferencia existe entre minimizar aristas y minimizar coste?
- ¿Qué representa la distancia provisional de un vértice?
- ¿Cuándo puede considerarse definitiva una distancia?
- ¿Qué significa relajar una arista?
- ¿Por qué se utiliza una cola de prioridad?
- ¿Cómo se reconstruye el camino mínimo?
- ¿Qué ocurre con los vértices no alcanzables?
- ¿Por qué Dijkstra no funciona correctamente con pesos negativos?
- ¿Qué complejidad tiene?
- ¿Cómo se aplica a navegación y planificación robótica?
- ¿Qué diferencia existe entre Dijkstra, BFS y A*?

Dijkstra introduce una idea esencial que aparecerá en muchos algoritmos posteriores:

```text
Mantener una solución provisional y mejorarla cuando se encuentra una alternativa más barata.
```

---

### 3.3.3. Motivación: del recorrido al camino óptimo

BFS y DFS permiten recorrer un grafo, pero no resuelven de forma general el problema de encontrar una ruta de coste mínimo en un grafo ponderado.

Supongamos:

```text
A --2-- B --2-- D
 \              /
  \----10------/
```

Existen dos caminos desde `A` hasta `D`:

```text
A → D
Coste = 10
```

y:

```text
A → B → D
Coste = 2 + 2 = 4
```

La conexión directa utiliza una sola arista, pero resulta más cara.

BFS tendería a interpretar `A → D` como el camino más corto en número de aristas. Dijkstra, en cambio, compara los costes acumulados y selecciona:

```text
A → B → D
```

porque su coste total es menor.

Esto permite modelar problemas reales donde cada arista representa:

- metros recorridos;
- segundos de desplazamiento;
- consumo energético;
- dificultad del terreno;
- riesgo;
- coste económico;
- penalización por giro;
- congestión;
- probabilidad transformada en coste.

---

### 3.3.4. Qué es un camino mínimo

Sea un grafo ponderado:

```text
G = (V, E, w)
```

donde:

- `V` es el conjunto de vértices;
- `E` es el conjunto de aristas;
- `w(u, v)` es el peso de la arista entre `u` y `v`.

Un camino desde `s` hasta `t` puede escribirse como:

```text
s = v₀, v₁, v₂, ..., vₖ = t
```

Su coste total es la suma de los pesos de sus aristas:

```text
coste = w(v₀, v₁) + w(v₁, v₂) + ... + w(vₖ₋₁, vₖ)
```

El camino mínimo es aquel que presenta el menor coste total entre todos los caminos posibles desde el origen hasta el destino.

Puede haber:

- un único camino mínimo;
- varios caminos mínimos con el mismo coste;
- ningún camino, si el destino no es alcanzable.

Dijkstra calcula la distancia mínima desde un origen `s` hacia todos los vértices alcanzables.

---

### 3.3.5. Grafos ponderados y significado de los pesos

El peso de una arista debe interpretarse según el problema.

| Contexto | Significado del peso |
|---|---|
| Red de carreteras | Distancia, tiempo o peaje |
| Robot móvil | Longitud, energía o riesgo |
| Red informática | Latencia o coste de transmisión |
| Logística | Tiempo o coste económico |
| Videojuego | Dificultad de atravesar una zona |
| Planificación | Coste de ejecutar una acción |
| Manipulación robótica | Tiempo o esfuerzo de una transición |
| Mapa topológico | Coste de desplazarse entre lugares |

Los pesos no tienen por qué ser enteros.

Ejemplo:

```text
A --1.7-- B
B --2.35-- C
```

Dijkstra puede trabajar con valores reales siempre que sean no negativos.

También puede haber peso cero:

```text
w(u, v) = 0
```

Esto es válido, aunque puede generar varios caminos mínimos equivalentes.

---

### 3.3.6. Intuición del algoritmo

Dijkstra puede imaginarse como una onda que se expande desde el origen, pero no avanza uniformemente por número de aristas.

La expansión depende del coste acumulado.

Supongamos:

```text
A --2-- B
A --7-- C
B --1-- D
D --2-- C
```

Desde `A`:

```text
distancia inicial a A = 0
distancia inicial a los demás = infinito
```

Primero se alcanza `B` con coste `2`.

Desde `B` se alcanza `D` con coste:

```text
2 + 1 = 3
```

Desde `D` se alcanza `C` con coste:

```text
3 + 2 = 5
```

Aunque existía una arista directa `A --7-- C`, la ruta:

```text
A → B → D → C
```

tiene coste `5` y es mejor.

La idea fundamental es:

1. elegir el vértice pendiente con menor coste conocido;
2. declarar definitiva su distancia;
3. intentar mejorar a través de él las distancias de sus vecinos;
4. repetir.

---

### 3.3.7. Condiciones necesarias

Dijkstra necesita que todos los pesos sean no negativos:

```text
w(u, v) ≥ 0
```

Puede utilizarse en:

- grafos dirigidos;
- grafos no dirigidos;
- grafos conexos;
- grafos no conexos;
- pesos enteros;
- pesos reales;
- pesos iguales a cero.

No debe utilizarse directamente cuando existen pesos negativos.

La razón es que Dijkstra considera definitiva la distancia del vértice seleccionado. Con una arista negativa podría aparecer más tarde una ruta más barata hacia un vértice que ya se había cerrado.

Para grafos con pesos negativos se estudian otros algoritmos, como Bellman-Ford.

---

### 3.3.8. Distancias provisionales y definitivas

Dijkstra mantiene una tabla de distancias:

```text
distancia[v]
```

Inicialmente:

```text
distancia[origen] = 0
distancia[resto] = infinito
```

Las distancias pasan por dos estados conceptuales.

#### Distancia provisional

Es la mejor ruta encontrada hasta el momento, pero todavía podría mejorar.

Ejemplo:

```text
distancia[C] = 9
```

Más adelante puede aparecer una ruta con coste `6`.

#### Distancia definitiva

Cuando un vértice es seleccionado como el pendiente con menor distancia y todos los pesos son no negativos, su distancia ya no puede mejorar.

Ese vértice puede considerarse:

```text
visitado
cerrado
finalizado
fijado
```

La terminología depende de la implementación, pero la idea es la misma.

> En Dijkstra, “visitar” un vértice suele significar fijar definitivamente su distancia, no simplemente descubrirlo.

---

### 3.3.9. Predecesores y árbol de caminos mínimos

Además de la distancia, Dijkstra guarda normalmente un predecesor:

```text
predecesor[v]
```

Este valor indica desde qué vértice se obtuvo la mejor ruta conocida hacia `v`.

Si se mejora la distancia de `D` desde `B`:

```text
predecesor[D] = B
```

Si más tarde aparece una ruta mejor desde `C`:

```text
predecesor[D] = C
```

Al finalizar, los predecesores forman un árbol de caminos mínimos con raíz en el origen, siempre que los vértices sean alcanzables y se elija un único predecesor por nodo.

Ejemplo:

```text
predecesor[B] = A
predecesor[C] = B
predecesor[D] = C
```

permite reconstruir:

```text
A → B → C → D
```

---

### 3.3.10. Cola de prioridad

Una implementación eficiente utiliza una **cola de prioridad**.

A diferencia de una cola FIFO, la cola de prioridad extrae el elemento con menor prioridad numérica.

En Dijkstra se almacenan pares:

```text
(distancia_provisional, vértice)
```

Ejemplo:

```text
(3, B)
(7, C)
(4, D)
```

El siguiente elemento extraído será:

```text
(3, B)
```

porque tiene la menor distancia.

En Python suele utilizarse:

```python
heapq
```

La cola de prioridad evita buscar manualmente el mínimo entre todos los vértices pendientes en cada iteración.

Una particularidad de `heapq` es que no ofrece una operación directa y sencilla para disminuir una prioridad ya almacenada. Una estrategia habitual consiste en insertar una nueva pareja con la distancia mejorada y descartar entradas antiguas al extraerlas.

Ejemplo:

```text
Se insertó antes: (9, C)
Se encuentra una mejora: (5, C)
```

Ambas pueden quedar temporalmente en la cola. Cuando se extrae `(9, C)`, se detecta que está desactualizada y se ignora.

---

### 3.3.11. Relajación de aristas

La operación central de Dijkstra se llama **relajación**.

Supongamos una arista:

```text
u → v
```

con peso:

```text
w(u, v)
```

Si la distancia conocida hasta `u` es:

```text
distancia[u]
```

entonces pasar por `u` produciría una ruta hacia `v` de coste:

```text
distancia[u] + w(u, v)
```

Se compara este coste con la distancia actual de `v`:

```text
si distancia[u] + w(u, v) < distancia[v]:
    distancia[v] = distancia[u] + w(u, v)
    predecesor[v] = u
```

Ejemplo:

```text
distancia[B] = 4
peso(B, D) = 3
distancia[D] = 10
```

La nueva ruta propuesta cuesta:

```text
4 + 3 = 7
```

Como:

```text
7 < 10
```

se actualiza:

```text
distancia[D] = 7
predecesor[D] = B
```

Relajar no significa eliminar la arista. Significa comprobar si utilizarla mejora la mejor solución conocida.

---

### 3.3.12. Pseudocódigo de Dijkstra

```text
DIJKSTRA(grafo, origen):

    para cada vértice v:
        distancia[v] = infinito
        predecesor[v] = ninguno

    distancia[origen] = 0

    crear cola de prioridad
    insertar (0, origen)

    mientras la cola no esté vacía:

        distancia_actual, u = extraer mínimo

        si la entrada está desactualizada:
            continuar

        para cada vecino v de u:

            nuevo_coste = distancia[u] + peso(u, v)

            si nuevo_coste < distancia[v]:

                distancia[v] = nuevo_coste
                predecesor[v] = u

                insertar (nuevo_coste, v)

    devolver distancias y predecesores
```

Si solo interesa un destino concreto, puede terminarse cuando ese destino se extrae de la cola con su distancia válida.

No debe terminarse simplemente cuando el destino se descubre por primera vez, porque su primera distancia puede no ser la mejor.

---

### 3.3.13. Ejemplo paso a paso

Consideremos el siguiente grafo no dirigido:

```text
A --4-- B --2-- D
|       |       |
1       1       3
|       |       |
C --2-- E --1-- F
```

Aristas:

```text
A-B = 4
A-C = 1
B-D = 2
B-E = 1
C-E = 2
D-F = 3
E-F = 1
```

Origen:

```text
A
```

#### Estado inicial

```text
A = 0
B = ∞
C = ∞
D = ∞
E = ∞
F = ∞
```

Cola:

```text
[(0, A)]
```

#### Procesar A

Desde `A`:

```text
A → B: 0 + 4 = 4
A → C: 0 + 1 = 1
```

Distancias:

```text
A = 0
B = 4
C = 1
D = ∞
E = ∞
F = ∞
```

El siguiente vértice es `C`, porque tiene distancia `1`.

#### Procesar C

Desde `C`:

```text
C → E: 1 + 2 = 3
```

Distancias:

```text
A = 0
B = 4
C = 1
D = ∞
E = 3
F = ∞
```

El siguiente vértice es `E`, con distancia `3`.

#### Procesar E

Desde `E`:

```text
E → B: 3 + 1 = 4
E → F: 3 + 1 = 4
```

La ruta hacia `B` empata con el coste ya conocido. Dependiendo de la política de actualización, puede mantenerse el predecesor anterior.

Distancias:

```text
A = 0
B = 4
C = 1
D = ∞
E = 3
F = 4
```

#### Procesar B

Desde `B`:

```text
B → D: 4 + 2 = 6
```

Distancias:

```text
A = 0
B = 4
C = 1
D = 6
E = 3
F = 4
```

#### Procesar F

Desde `F`:

```text
F → D: 4 + 3 = 7
```

No mejora:

```text
7 > 6
```

Por tanto, `D` mantiene distancia `6`.

#### Procesar D

No aparece ninguna mejora.

Resultado final:

```text
A = 0
B = 4
C = 1
D = 6
E = 3
F = 4
```

Un camino mínimo desde `A` hasta `F` es:

```text
A → C → E → F
```

con coste:

```text
1 + 2 + 1 = 4
```

---

### 3.3.14. Reconstrucción del camino mínimo

Las distancias indican el coste, pero no muestran directamente la secuencia de vértices.

Para reconstruir el camino hacia un destino se siguen los predecesores desde el destino hasta el origen.

Ejemplo:

```text
predecesor[F] = E
predecesor[E] = C
predecesor[C] = A
predecesor[A] = ninguno
```

Recorrido inverso:

```text
F ← E ← C ← A
```

Después se invierte:

```text
A → C → E → F
```

Pseudocódigo:

```text
camino = []
actual = destino

mientras actual exista:
    añadir actual al camino
    actual = predecesor[actual]

invertir camino
```

Si el destino tiene distancia infinita, no existe un camino desde el origen.

---

### 3.3.15. Un destino o todos los destinos

Dijkstra puede utilizarse de dos formas.

#### Un origen y todos los destinos

Se ejecuta hasta vaciar la cola.

Resultado:

```text
distancia mínima desde s hacia cada vértice alcanzable
```

Es útil para:

- construir tablas de rutas;
- calcular un árbol de caminos mínimos;
- analizar accesibilidad;
- responder a múltiples consultas desde el mismo origen.

#### Un origen y un destino

Puede detenerse cuando el destino se extrae correctamente de la cola de prioridad.

En ese instante su distancia ya es definitiva.

Es útil cuando solo interesa una ruta concreta:

```text
inicio → objetivo
```

> No debe detenerse al insertar el destino por primera vez, sino al seleccionarlo como mínimo definitivo.

---

### 3.3.16. Dijkstra en grafos dirigidos

Dijkstra también funciona en grafos dirigidos.

En ese caso, al procesar `u` solo se consideran las aristas salientes:

```text
u → v
```

Una arista:

```text
A → B
```

no implica que exista:

```text
B → A
```

Ejemplo:

```text
A --2→ B
B --3→ C
C --1→ A
```

Las rutas posibles dependen de la orientación.

El algoritmo no cambia en lo esencial:

- selecciona el vértice con menor distancia;
- recorre sus vecinos alcanzables mediante aristas salientes;
- relaja esas aristas.

---

### 3.3.17. Vértices no alcanzables

En un grafo no conexo puede haber vértices que no se alcanzan desde el origen.

Ejemplo:

```text
A -- B -- C       D -- E
```

Desde `A`, Dijkstra visita:

```text
A, B, C
```

pero no puede llegar a:

```text
D, E
```

Sus distancias permanecen:

```text
∞
```

y sus predecesores:

```text
ninguno
```

Esto no significa que el algoritmo haya fallado. Significa que no existe ningún camino desde el origen hacia esos vértices.

---

### 3.3.18. Pesos iguales a cero

Dijkstra permite pesos cero:

```text
w(u, v) = 0
```

Ejemplo:

```text
A --0-- B --2-- C
A --2-- C
```

Existen dos caminos hacia `C`:

```text
A → C = 2
A → B → C = 0 + 2 = 2
```

Ambos son mínimos.

Los pesos cero pueden provocar empates y varios árboles de predecesores igualmente válidos.

Debe distinguirse entre:

```text
peso cero
```

y:

```text
ausencia de arista
```

En una matriz de adyacencia ponderada, usar `0` para ambas cosas puede ser ambiguo. Una alternativa es usar:

```text
∞
None
```

para representar la ausencia de conexión.

---

### 3.3.19. Por qué Dijkstra no admite pesos negativos

Supongamos:

```text
A → B = 2
A → C = 5
C → B = -10
```

Dijkstra podría fijar primero:

```text
distancia[B] = 2
```

porque `B` parece el vértice más cercano.

Sin embargo, después aparece:

```text
A → C → B = 5 + (-10) = -5
```

La distancia correcta a `B` sería `-5`, no `2`.

El algoritmo ya había considerado definitiva la distancia de `B`, por lo que se rompe su principio de funcionamiento.

Los pesos negativos permiten que una ruta más larga en número de aristas reduzca retroactivamente un coste ya fijado.

Para esos casos se utiliza Bellman-Ford, siempre que no existan ciclos negativos alcanzables que hagan que el coste pueda disminuir indefinidamente.

---

### 3.3.20. Idea de corrección

La validez de Dijkstra se apoya en los pesos no negativos.

Supongamos que `u` es el vértice pendiente con menor distancia provisional.

Cualquier ruta alternativa hacia `u` que pase antes por otro vértice pendiente tendría que alcanzar primero ese otro vértice.

Pero ese vértice tiene una distancia provisional mayor o igual que la de `u`.

Como las aristas restantes no pueden tener peso negativo, continuar desde él no puede reducir el coste por debajo de la distancia ya conocida para `u`.

Por tanto:

```text
la distancia de u puede fijarse definitivamente
```

Esta propiedad deja de ser cierta con pesos negativos.

---

### 3.3.21. Complejidad computacional

La complejidad depende de la representación del grafo y de la estructura utilizada para seleccionar el mínimo.

#### Matriz de adyacencia y búsqueda lineal

En cada iteración se busca el vértice mínimo recorriendo todos los vértices.

Complejidad:

```text
O(V²)
```

Puede ser razonable para grafos densos o ejemplos pequeños.

#### Lista de adyacencia y montículo binario

Utilizando una cola de prioridad:

```text
O((V + E) log V)
```

En muchos grafos conexos se expresa de forma simplificada como:

```text
O(E log V)
```

Memoria aproximada:

```text
O(V + E)
```

porque se almacenan:

- listas de adyacencia;
- distancias;
- predecesores;
- vértices finalizados;
- entradas de la cola de prioridad.

La cola puede contener entradas antiguas si se utiliza la estrategia de insertar nuevas prioridades sin eliminar las anteriores.

---

### 3.3.22. Relación con listas de adyacencia

Dijkstra necesita obtener con frecuencia:

```text
vecinos de u y peso de cada arista
```

Una lista de adyacencia ponderada puede representarse así:

```python
grafo = {
    "A": [("B", 4), ("C", 1)],
    "B": [("A", 4), ("D", 2)],
    "C": [("A", 1), ("E", 2)],
}
```

Al procesar `A`, solo se recorren:

```text
("B", 4)
("C", 1)
```

Esto resulta eficiente para grafos dispersos.

En NetworkX, el acceso puede realizarse conceptualmente mediante:

```python
for vecino, datos in grafo[actual].items():
    peso = datos["weight"]
```

La forma exacta depende de si se usa `Graph`, `DiGraph`, `MultiGraph` o `MultiDiGraph`.

---

### 3.3.23. Dijkstra y NetworkX

NetworkX incorpora funciones para calcular caminos mínimos ponderados.

Conceptualmente pueden utilizarse operaciones como:

```python
nx.dijkstra_path(...)
nx.dijkstra_path_length(...)
nx.single_source_dijkstra(...)
```

Estas funciones son útiles para:

- verificar una implementación propia;
- comparar resultados;
- resolver problemas reales rápidamente;
- evitar errores en código de producción.

Sin embargo, implementar Dijkstra manualmente sigue siendo importante para entender:

- la relajación;
- la cola de prioridad;
- las distancias provisionales;
- los predecesores;
- el árbol de caminos mínimos;
- la condición de parada.

En el ejemplo del apartado se realizará una implementación paso a paso para poder animar el algoritmo.

---

### 3.3.24. Aplicaciones generales

| Aplicación | Uso de Dijkstra |
|---|---|
| Navegación vial | Ruta de menor distancia o tiempo |
| Redes informáticas | Camino de menor latencia |
| Logística | Ruta de menor coste de transporte |
| Videojuegos | Movimiento sobre mapas ponderados |
| Planificación | Secuencia de acciones de menor coste |
| Sistemas de transporte | Conexiones con tiempos variables modelados como pesos |
| Redes eléctricas | Análisis de rutas con costes definidos |
| Mapas topológicos | Ruta entre lugares conectados |
| Diseño de circuitos | Búsqueda de conexiones de coste reducido |
| Análisis de redes | Distancias ponderadas entre nodos |

Dijkstra es especialmente útil cuando:

- el grafo es conocido;
- los pesos son no negativos;
- no se dispone de una heurística fiable;
- se necesita optimalidad respecto al coste definido.

---

### 3.3.25. Aplicaciones en robótica

En robótica, un grafo puede representar posiciones, regiones, configuraciones o tareas.

| Problema robótico | Vértices | Aristas | Peso |
|---|---|---|---|
| Mapa topológico | Lugares | Pasillos | Distancia o tiempo |
| Grid de navegación | Celdas | Movimientos | Coste del terreno |
| Roadmap | Configuraciones | Movimientos válidos | Longitud del movimiento |
| Planificación de tareas | Estados | Acciones | Tiempo o energía |
| Robot manipulador | Configuraciones articulares | Transiciones | Esfuerzo o distancia |
| Multi-robot | Puntos de encuentro | Rutas | Tiempo o congestión |
| Inspección | Zonas | Desplazamientos | Coste energético |
| Navegación semántica | Habitaciones | Conexiones | Riesgo o preferencia |

Ejemplo de mapa topológico:

```text
Entrada --3-- Pasillo --2-- Laboratorio
   \                 /
    \------8--------/
```

Dijkstra selecciona:

```text
Entrada → Pasillo → Laboratorio
```

con coste:

```text
3 + 2 = 5
```

en lugar de la conexión directa de coste `8`.

En un robot real, el peso puede combinar varios factores:

```text
coste = distancia
      + penalización por riesgo
      + penalización por pendiente
      + penalización por congestión
```

Mientras el coste total de cada arista sea no negativo, Dijkstra puede trabajar con esa función.

---

### 3.3.26. Comparación con BFS, DFS y A*

| Característica | BFS | DFS | Dijkstra | A* |
|---|---|---|---|---|
| Tipo de grafo | Normalmente no ponderado | Ponderado o no | Ponderado | Ponderado |
| Estructura principal | Cola FIFO | Pila LIFO | Cola de prioridad | Cola de prioridad |
| Objetivo habitual | Menor número de aristas | Recorrido profundo | Menor coste | Menor coste hacia un objetivo |
| Usa pesos | No | No para decidir el recorrido | Sí | Sí |
| Usa heurística | No | No | No | Sí |
| Garantiza camino mínimo | Sí, sin pesos o pesos iguales | No | Sí, pesos no negativos | Sí, con condiciones sobre la heurística |
| Explora desde el origen | Por niveles | Por ramas | Por coste acumulado | Por coste acumulado y estimación |
| Destino concreto | Posible | Posible | Posible | Especialmente adecuado |

Dijkstra puede entenderse como una generalización de BFS.

Si todas las aristas tienen el mismo peso:

```text
w = 1
```

el orden de expansión de Dijkstra se aproxima al recorrido por niveles de BFS.

A* añade una heurística:

```text
f(n) = g(n) + h(n)
```

donde:

- `g(n)` es el coste acumulado;
- `h(n)` estima el coste restante.

Dijkstra equivale conceptualmente a A* con:

```text
h(n) = 0
```

---

### 3.3.27. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `03_caminos_minimos_dijkstra.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/03_caminos_minimos_dijkstra.py)

El script está guardado en:

```text
Grafos/03_algoritmos/03_caminos_minimos_dijkstra.py
```

Este archivo se encarga de:

1. crear el grafo ponderado;
2. comprobar que no existan pesos negativos;
3. ejecutar Dijkstra paso a paso;
4. actualizar distancias y predecesores;
5. registrar los estados intermedios;
6. reconstruir el camino mínimo;
7. comprobar el resultado con NetworkX.

En este apartado solo se muestra el código que crea el grafo y calcula Dijkstra. La clase utilizada para representar la animación no se incluye aquí.

#### Creación del grafo ponderado

La función `crear_grafo_dijkstra()` construye un grafo no dirigido con doce vértices y varias rutas alternativas:

```python
def crear_grafo_dijkstra():
    """
    Crea un grafo ponderado no dirigido para estudiar Dijkstra.

    El grafo contiene varias rutas alternativas. Algunas distancias
    provisionales se actualizan más de una vez antes de convertirse
    en definitivas.
    """

    grafo = nx.Graph()

    grafo.add_weighted_edges_from([
        ("A", "B", 7),
        ("A", "C", 3),
        ("A", "D", 12),

        ("B", "C", 2),
        ("B", "E", 6),
        ("B", "F", 8),

        ("C", "D", 4),
        ("C", "E", 3),
        ("C", "F", 9),

        ("D", "F", 2),
        ("D", "G", 7),

        ("E", "F", 1),
        ("E", "H", 5),

        ("F", "G", 3),
        ("F", "H", 4),
        ("F", "I", 7),

        ("G", "I", 2),
        ("G", "J", 6),

        ("H", "I", 2),
        ("H", "K", 7),

        ("I", "J", 3),
        ("I", "K", 4),
        ("I", "L", 8),

        ("J", "L", 2),
        ("K", "L", 2),
    ])

    return grafo
```

Cada tupla tiene la forma:

```text
(origen, destino, peso)
```

Por ejemplo:

```python
("A", "C", 3)
```

indica que existe una arista no dirigida entre `A` y `C` con coste `3`.

El grafo contiene conexiones suficientemente variadas para que algunas distancias provisionales sean sustituidas por otras mejores durante la ejecución.

#### Comprobación de pesos no negativos

Dijkstra necesita que todos los pesos sean mayores o iguales que cero. La función `validar_pesos_no_negativos()` comprueba esta condición antes de iniciar el algoritmo:

```python
def validar_pesos_no_negativos(grafo):
    """
    Comprueba la condición necesaria para utilizar Dijkstra.
    """

    for origen, destino, datos in grafo.edges(data=True):
        peso = datos.get("weight", 1)

        if peso < 0:
            raise ValueError(
                "Dijkstra no admite pesos negativos. "
                f"La arista {origen}-{destino} tiene peso {peso}."
            )
```

Si alguna arista tiene peso negativo, el programa se detiene mediante una excepción.

Esto evita utilizar Dijkstra en un problema para el que no puede garantizar el resultado correcto.

#### Registro de los estados del algoritmo

La función `crear_estado_dijkstra()` guarda una copia del estado del algoritmo después de cada operación importante:

```python
def crear_estado_dijkstra(
    current,
    distances,
    predecessors,
    finalized,
    priority_queue,
    message,
    active_edge=None,
    action=None,
    candidate=None,
    old_distance=None,
    edge_weight=None,
    final_path=None,
):
    """
    Crea una copia independiente de un estado de Dijkstra.

    Guardar copias es necesario porque las distancias, los predecesores
    y la cola cambian durante las siguientes iteraciones.
    """

    return {
        "current": current,
        "distances": dict(distances),
        "predecessors": dict(predecessors),
        "finalized": set(finalized),
        "priority_queue": sorted(list(priority_queue)),
        "active_edge": active_edge,
        "action": action,
        "candidate": candidate,
        "old_distance": old_distance,
        "edge_weight": edge_weight,
        "final_path": list(final_path or []),
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información almacenada |
|---|---|
| `current` | Vértice procesado en el paso actual |
| `distances` | Mejor distancia conocida hacia cada vértice |
| `predecessors` | Predecesor actual de cada vértice |
| `finalized` | Vértices cuya distancia ya es definitiva |
| `priority_queue` | Contenido de la cola de prioridad |
| `active_edge` | Arista examinada en ese instante |
| `action` | Tipo de operación realizada |
| `candidate` | Nueva distancia candidata |
| `old_distance` | Distancia anterior del vecino |
| `edge_weight` | Peso de la arista examinada |
| `final_path` | Camino mínimo reconstruido al terminar |
| `message` | Explicación breve del paso |

La función copia los diccionarios, conjuntos y listas para evitar que los estados anteriores cambien al continuar la ejecución.

#### Reconstrucción del camino mínimo

Las distancias indican el coste mínimo, pero no contienen directamente la secuencia completa de vértices.

La función `reconstruir_camino()` sigue los predecesores desde el destino hasta el origen:

```python
def reconstruir_camino(predecesores, origen, destino):
    """
    Reconstruye el camino mínimo siguiendo predecesores hacia atrás.
    """

    if origen == destino:
        return [origen]

    if predecesores.get(destino) is None:
        return []

    camino_inverso = []
    actual = destino

    while actual is not None:
        camino_inverso.append(actual)

        if actual == origen:
            break

        actual = predecesores.get(actual)

    if not camino_inverso or camino_inverso[-1] != origen:
        return []

    return list(reversed(camino_inverso))
```

El recorrido se construye primero en sentido inverso:

```text
destino → predecesor → predecesor → ... → origen
```

Después se invierte para obtener:

```text
origen → ... → destino
```

Si el destino no tiene predecesor y no coincide con el origen, la función devuelve una lista vacía porque no existe un camino alcanzable.

#### Ejecución de Dijkstra paso a paso

La función principal es `ejecutar_dijkstra_por_pasos()`:

```python
def ejecutar_dijkstra_por_pasos(grafo, origen, destino):
    """
    Ejecuta Dijkstra y registra cada selección y relajación.

    La cola de prioridad contiene pares:

        (distancia_provisional, vértice)

    Cuando una distancia mejora, se inserta una nueva entrada. Las entradas
    antiguas permanecen en el montículo y se descartan al extraerlas.
    """

    if origen not in grafo:
        raise ValueError(f"El origen {origen!r} no existe en el grafo.")

    if destino not in grafo:
        raise ValueError(f"El destino {destino!r} no existe en el grafo.")

    validar_pesos_no_negativos(grafo)

    distancias = {
        nodo: float("inf")
        for nodo in grafo.nodes()
    }

    predecesores = {
        nodo: None
        for nodo in grafo.nodes()
    }

    distancias[origen] = 0

    cola_prioridad = [(0, origen)]
    definitivos = set()
    orden_definitivo = []
    estados = []

    estados.append(
        crear_estado_dijkstra(
            current=None,
            distances=distancias,
            predecessors=predecesores,
            finalized=definitivos,
            priority_queue=cola_prioridad,
            action="initial",
            message=(
                f"Inicialización: d({origen}) = 0 y el resto de "
                "distancias se establece a infinito."
            ),
        )
    )

    while cola_prioridad:
        distancia_extraida, actual = heapq.heappop(cola_prioridad)

        # Una misma entrada puede haber quedado desactualizada después
        # de encontrar una ruta mejor.
        if (
            actual in definitivos
            or distancia_extraida != distancias[actual]
        ):
            estados.append(
                crear_estado_dijkstra(
                    current=actual,
                    distances=distancias,
                    predecessors=predecesores,
                    finalized=definitivos,
                    priority_queue=cola_prioridad,
                    action="stale",
                    message=(
                        f"Se descarta la entrada ({distancia_extraida}, "
                        f"{actual}) porque ya no representa la mejor "
                        "distancia conocida."
                    ),
                )
            )
            continue

        definitivos.add(actual)
        orden_definitivo.append(actual)

        estados.append(
            crear_estado_dijkstra(
                current=actual,
                distances=distancias,
                predecessors=predecesores,
                finalized=definitivos,
                priority_queue=cola_prioridad,
                action="select",
                message=(
                    f"{actual} tiene la menor distancia provisional "
                    f"({distancias[actual]}) y pasa a ser definitivo."
                ),
            )
        )

        for vecino in sorted(grafo.neighbors(actual)):
            peso = grafo[actual][vecino].get("weight", 1)

            # Una distancia definitiva no necesita volver a relajarse.
            if vecino in definitivos:
                estados.append(
                    crear_estado_dijkstra(
                        current=actual,
                        distances=distancias,
                        predecessors=predecesores,
                        finalized=definitivos,
                        priority_queue=cola_prioridad,
                        active_edge=(actual, vecino),
                        action="already_finalized",
                        edge_weight=peso,
                        message=(
                            f"{vecino} ya tiene una distancia definitiva; "
                            f"la arista {actual}-{vecino} no se relaja."
                        ),
                    )
                )
                continue

            distancia_anterior = distancias[vecino]
            candidata = distancias[actual] + peso

            if candidata < distancia_anterior:
                distancias[vecino] = candidata
                predecesores[vecino] = actual

                heapq.heappush(
                    cola_prioridad,
                    (candidata, vecino),
                )

                estados.append(
                    crear_estado_dijkstra(
                        current=actual,
                        distances=distancias,
                        predecessors=predecesores,
                        finalized=definitivos,
                        priority_queue=cola_prioridad,
                        active_edge=(actual, vecino),
                        action="improvement",
                        candidate=candidata,
                        old_distance=distancia_anterior,
                        edge_weight=peso,
                        message=(
                            f"Mejora para {vecino}: su distancia pasa de "
                            f"{distancia_anterior} a {candidata} y su "
                            f"predecesor pasa a ser {actual}."
                        ),
                    )
                )
            else:
                estados.append(
                    crear_estado_dijkstra(
                        current=actual,
                        distances=distancias,
                        predecessors=predecesores,
                        finalized=definitivos,
                        priority_queue=cola_prioridad,
                        active_edge=(actual, vecino),
                        action="no_improvement",
                        candidate=candidata,
                        old_distance=distancia_anterior,
                        edge_weight=peso,
                        message=(
                            f"La ruta hacia {vecino} pasando por {actual} "
                            f"costaría {candidata}; no mejora su distancia "
                            f"actual ({distancia_anterior})."
                        ),
                    )
                )

    camino_minimo = reconstruir_camino(
        predecesores=predecesores,
        origen=origen,
        destino=destino,
    )

    estados.append(
        crear_estado_dijkstra(
            current=None,
            distances=distancias,
            predecessors=predecesores,
            finalized=definitivos,
            priority_queue=cola_prioridad,
            action="finished",
            final_path=camino_minimo,
            message=(
                "Dijkstra ha terminado: la cola está vacía, todas las "
                "distancias alcanzables son definitivas y se resalta el "
                f"camino mínimo hasta {destino}."
            ),
        )
    )

    return {
        "states": estados,
        "distances": distancias,
        "predecessors": predecesores,
        "finalization_order": orden_definitivo,
        "path": camino_minimo,
        "path_cost": distancias[destino],
    }
```

La inicialización establece:

```python
distancias[origen] = 0
cola_prioridad = [(0, origen)]
```

El resto de vértices comienza con distancia infinita.

En cada iteración se extrae la entrada con menor coste:

```python
distancia_extraida, actual = heapq.heappop(cola_prioridad)
```

Si la entrada está desactualizada o el vértice ya tiene distancia definitiva, se ignora:

```python
if (
    actual in definitivos
    or distancia_extraida != distancias[actual]
):
    continue
```

Cuando la entrada es válida, su distancia pasa a ser definitiva:

```python
definitivos.add(actual)
orden_definitivo.append(actual)
```

Después se relajan las aristas hacia sus vecinos:

```python
distancia_anterior = distancias[vecino]
candidata = distancias[actual] + peso
```

Si la ruta candidata es mejor:

```python
if candidata < distancia_anterior:
    distancias[vecino] = candidata
    predecesores[vecino] = actual
```

se actualizan la distancia y el predecesor, y se introduce una nueva entrada en la cola:

```python
heapq.heappush(
    cola_prioridad,
    (candidata, vecino),
)
```

Al terminar, la función devuelve:

- todos los estados intermedios;
- las distancias definitivas;
- los predecesores;
- el orden de finalización;
- el camino mínimo hacia el destino;
- el coste total del camino.

#### Comprobación con NetworkX

El resultado calculado manualmente se compara con la implementación de NetworkX:

```python
def comprobar_con_networkx(grafo, origen, resultado):
    """
    Verifica distancias y camino mínimo con la implementación de NetworkX.
    """

    distancias_networkx, caminos_networkx = nx.single_source_dijkstra(
        grafo,
        source=origen,
        weight="weight",
    )

    distancias_coinciden = all(
        resultado["distances"][nodo] == distancias_networkx.get(
            nodo,
            float("inf"),
        )
        for nodo in grafo.nodes()
    )

    camino_networkx = caminos_networkx.get(
        resultado["path"][-1],
        [],
    ) if resultado["path"] else []

    camino_coincide = resultado["path"] == camino_networkx

    return {
        "distances_match": distancias_coinciden,
        "path_match": camino_coincide,
        "networkx_path": camino_networkx,
    }
```

Esta función comprueba por separado:

```text
Todas las distancias calculadas
Camino mínimo reconstruido
```

La comparación sirve como verificación adicional de la implementación manual.

> **Idea clave:**  
> Dijkstra transforma progresivamente distancias provisionales en distancias definitivas. Cada mejora modifica tanto el coste conocido como el predecesor utilizado para reconstruir la ruta.

---

### 3.3.28. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `03_caminos_minimos_dijkstra.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/03_caminos_minimos_dijkstra.png)

![Estado final del algoritmo de Dijkstra](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/03_caminos_minimos_dijkstra.png)

La imagen representa el estado final del algoritmo iniciado en `A` y dirigido hacia `L`.

A la izquierda aparecen las tarjetas de los vértices. Cada tarjeta contiene:

```text
Vértice
Distancia
Predecesor
```

Al finalizar, todas las tarjetas aparecen con el color asociado a una distancia definitiva.

Las distancias y predecesores obtenidos son:

| Vértice | Distancia | Predecesor |
|---|---:|---|
| A | 0 | — |
| B | 5 | C |
| C | 3 | A |
| D | 7 | C |
| E | 6 | C |
| F | 7 | E |
| G | 10 | F |
| H | 11 | E |
| I | 12 | G |
| J | 15 | I |
| K | 16 | I |
| L | 17 | J |

Las aristas verdes forman el árbol de predecesores generado por Dijkstra.

El camino mínimo desde `A` hasta `L` aparece resaltado en rojo:

```text
A → C → E → F → G → I → J → L
```

Su coste total es:

```text
3 + 3 + 1 + 3 + 2 + 3 + 2 = 17
```

Los números situados junto a las aristas representan sus pesos, mientras que las etiquetas `d=...` colocadas sobre los vértices indican la distancia mínima acumulada desde `A`.

Debajo del grafo aparece la cola de prioridad. En el estado final se muestra vacía porque ya no queda ningún vértice pendiente de procesar.

> **Interpretación:**  
> El árbol verde reúne los mejores predecesores de todos los vértices, mientras que el camino rojo selecciona únicamente la rama del árbol que conecta el origen `A` con el destino `L`.

---

### 3.3.29. Vídeo o demostración visual

[03_caminos_minimos_dijkstra.webm](https://github.com/user-attachments/assets/0ce0b207-ba6f-4bff-bde2-1434988e54f9)

El vídeo muestra la ejecución completa de Dijkstra desde la inicialización hasta la reconstrucción del camino mínimo.

Durante la animación se observa:

1. la asignación de distancia `0` al origen `A`;
2. la asignación inicial de infinito al resto de vértices;
3. la introducción del origen en la cola de prioridad;
4. la extracción del vértice con menor distancia provisional;
5. el cambio de una tarjeta de provisional a definitiva;
6. el examen de las aristas del vértice actual;
7. el cálculo de cada nueva distancia candidata;
8. la actualización de una distancia cuando aparece una ruta mejor;
9. el cambio del predecesor de un vértice;
10. la inserción de nuevas entradas en la cola de prioridad;
11. el descarte de entradas antiguas o desactualizadas;
12. la construcción progresiva del árbol de predecesores;
13. el vaciado final de la cola;
14. el resaltado del camino mínimo hasta `L`.

La cola de prioridad aparece en todo momento debajo del grafo.

Sus elementos se muestran mediante pares conceptuales:

```text
(distancia provisional, vértice)
```

El primer elemento representa el candidato con menor prioridad y, por tanto, el siguiente vértice que puede pasar a tener una distancia definitiva.

Las tarjetas situadas a la izquierda permiten seguir dos valores fundamentales:

```text
distancia actual
predecesor actual
```

Su color permite reconocer el estado de cada vértice:

```text
Gris       → todavía no alcanzado
Amarillo   → distancia provisional
Azul       → distancia definitiva
Borde rojo → vértice actual
```

Durante una relajación puede observarse cómo una tarjeta cambia de contenido. Por ejemplo, un vértice puede comenzar con:

```text
d = ∞
pred = —
```

y pasar posteriormente a:

```text
d = 12
pred = C
```

Si se encuentra una ruta mejor, ambos valores pueden volver a cambiar antes de convertirse en definitivos.

Las aristas también cambian según su función:

```text
Gris   → arista del grafo original
Verde  → arista del árbol de predecesores
Rojo   → camino mínimo final
```

Al finalizar el vídeo:

- todos los vértices alcanzables tienen distancia definitiva;
- la cola de prioridad está vacía;
- el árbol de predecesores está completo;
- el camino mínimo desde `A` hasta `L` aparece resaltado;
- el coste final del destino es `17`.

> **Idea visual principal:**  
> La animación muestra que Dijkstra no elige una ruta completa de una sola vez. Construye la solución gradualmente, mejorando distancias provisionales hasta que pueden considerarse definitivas.

---

### 3.3.30. Errores comunes

| Error | Consecuencia |
|---|---|
| Usar pesos negativos | El resultado puede ser incorrecto |
| Confundir menor número de aristas con menor coste | Se selecciona una ruta equivocada |
| Marcar un vértice como definitivo demasiado pronto | Se bloquean posibles mejoras |
| Detenerse al descubrir el destino | La primera ruta encontrada puede no ser mínima |
| No actualizar el predecesor | No puede reconstruirse el camino |
| Olvidar insertar la prioridad mejorada | La nueva distancia no se procesa correctamente |
| No ignorar entradas antiguas del `heap` | Se repiten procesamientos innecesarios |
| Usar `0` como ausencia de arista y como peso válido | Aparece ambigüedad |
| No comprobar vértices no alcanzables | La reconstrucción puede fallar |
| Sumar infinito sin control conceptual | Se dificulta interpretar estados |
| Usar la arista en sentido incorrecto | Error en grafos dirigidos |
| Suponer que el árbol de Dijkstra contiene todas las aristas | Se confunde el grafo original con el resultado |
| No definir claramente el coste | La ruta óptima matemáticamente puede no ser útil en la práctica |

Regla esencial:

> La distancia de un vértice solo se considera definitiva cuando se extrae como el mínimo válido de la cola de prioridad.

---

### 3.3.31. Relación con Graph SLAM

Dijkstra y Graph SLAM utilizan grafos, pero resuelven problemas diferentes.

#### Dijkstra

Busca una ruta de coste mínimo:

```text
vértice inicial → vértice objetivo
```

Las variables principales son:

- distancias acumuladas;
- pesos de aristas;
- predecesores.

#### Graph SLAM

Optimiza poses y landmarks para reducir errores de medición.

Las variables principales son:

- posiciones;
- orientaciones;
- observaciones;
- restricciones;
- incertidumbres.

Dijkstra puede utilizarse sobre un mapa obtenido mediante SLAM para planificar una ruta. El flujo conceptual sería:

```text
Sensores
    ↓
SLAM construye o corrige el mapa
    ↓
El mapa se convierte en grafo de navegación
    ↓
Dijkstra encuentra una ruta de coste mínimo
    ↓
El controlador ejecuta la trayectoria
```

Por tanto:

> Graph SLAM estima el mapa y las poses; Dijkstra planifica una ruta sobre una representación navegable de ese mapa.

---

### 3.3.32. Resumen del apartado

Ideas principales:

- Dijkstra calcula caminos mínimos en grafos ponderados.
- Los pesos deben ser no negativos.
- El coste de un camino es la suma de los pesos de sus aristas.
- Cada vértice mantiene una distancia provisional.
- El origen comienza con distancia `0`.
- Los demás vértices comienzan con distancia infinita.
- Se selecciona el vértice pendiente con menor distancia.
- Su distancia puede fijarse definitivamente.
- La operación principal es la relajación de aristas.
- Si aparece una ruta mejor, se actualizan distancia y predecesor.
- Una cola de prioridad mejora la eficiencia.
- Los predecesores permiten reconstruir caminos.
- El algoritmo puede calcular un destino o todos los destinos.
- Los vértices no alcanzables permanecen a distancia infinita.
- Los pesos cero son válidos.
- Los pesos negativos invalidan la garantía de Dijkstra.
- Con lista de adyacencia y montículo, la complejidad es `O((V + E) log V)`.
- En robótica se aplica a navegación, mapas topológicos y planificación con costes.
- Dijkstra no utiliza heurística.
- A* puede entenderse como una extensión guiada de Dijkstra.

---

### 3.3.33. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Dijkstra trabaja con vértices, aristas, vecinos y pesos |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Necesita comprender grafos ponderados y dirigidos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Calcula caminos mínimos y produce un árbol de predecesores |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Se implementa eficientemente con listas de adyacencia ponderadas |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS encuentra caminos mínimos cuando todas las aristas tienen el mismo coste |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | DFS recorre en profundidad, pero no minimiza costes |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* añade una heurística para dirigir la búsqueda |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | Bellman-Ford y Floyd-Warshall resuelven variantes diferentes |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | Dijkstra permite planificar rutas sobre mapas topológicos o discretizados |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Puede buscar rutas en roadmaps y grafos de configuraciones |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#61-introducción-a-slam) | Un mapa estimado mediante SLAM puede alimentar un planificador |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Ambos usan grafos, aunque Dijkstra busca rutas y SLAM optimiza poses |

---

### 3.3.34. Posibles relaciones con otras disciplinas

| Disciplina | Relación con Dijkstra |
|---|---|
| Robótica móvil | Planificación de rutas con distancia, tiempo o energía |
| Inteligencia artificial | Búsqueda óptima en espacios de estados ponderados |
| Logística | Rutas de transporte de menor coste |
| Telecomunicaciones | Selección de rutas con menor latencia |
| Videojuegos | Navegación de personajes sobre mapas ponderados |
| Sistemas de transporte | Cálculo de trayectos entre estaciones |
| Operaciones | Optimización de movimientos y secuencias |
| Automatización | Selección de flujos de ejecución de menor coste |
| Matemática discreta | Caminos, pesos, árboles y optimalidad |
| ROS2 | Base conceptual de planificadores globales sobre mapas |
| Gazebo | Pruebas de navegación y planificación en simulación |
| Graph SLAM | Planificación posterior sobre mapas estimados |
| Manipulación robótica | Caminos sobre grafos de configuraciones |
| Redes informáticas | Enrutamiento y cálculo de distancias |

---

### 3.3.35. Siguiente lectura recomendada

Después de estudiar Dijkstra, las siguientes lecturas recomendadas son:

1. [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a)  
   Para añadir una heurística que dirija la búsqueda hacia un objetivo.

2. [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos)  
   Para estudiar Bellman-Ford, Floyd-Warshall, pesos negativos y caminos entre todos los pares.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para aplicar caminos mínimos a mapas y robots móviles.

4. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento)  
   Para conectar Dijkstra con roadmaps, configuraciones y movimiento robótico.

> **Idea de continuidad:**  
> Dijkstra introduce la búsqueda óptima basada en costes acumulados. A* conservará esa base, pero añadirá información heurística para orientar la exploración hacia el destino.

<a id="3-4-caminos-minimos-con-a-star"></a>

## 3.4. Caminos mínimos con A*

El algoritmo **A\***, leído normalmente como “A estrella”, permite encontrar un camino de coste mínimo entre un origen y un objetivo utilizando dos tipos de información:

1. el coste real acumulado desde el origen;
2. una estimación del coste que todavía queda hasta el destino.

Dijkstra decide qué vértice explorar utilizando únicamente el coste recorrido. A\* añade una **heurística** que orienta la búsqueda hacia el objetivo.

Su función de evaluación es:

```text
f(n) = g(n) + h(n)
```

donde:

- `g(n)` es el coste real conocido desde el origen hasta `n`;
- `h(n)` es una estimación del coste desde `n` hasta el objetivo;
- `f(n)` es el coste total estimado de una solución que pasa por `n`.

> **Idea principal:**  
> A\* combina lo que ya ha costado llegar hasta un vértice con una estimación de lo que todavía falta.

Si la heurística cumple determinadas condiciones, A\* conserva la garantía de encontrar un camino óptimo. Al mismo tiempo, puede explorar muchos menos vértices que Dijkstra porque concentra la búsqueda en las regiones que parecen conducir al destino.

---

### 3.4.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    ASTAR["3.4. Caminos mínimos con A*"]

    SEC3 --> ASTAR

    ASTAR --> I["Intuición del algoritmo"]
    ASTAR --> F["Función f(n) = g(n) + h(n)"]
    ASTAR --> H["Heurísticas"]
    ASTAR --> O["Conjuntos abierto y cerrado"]
    ASTAR --> GRID["A* sobre una cuadrícula"]
    ASTAR --> ROB["Aplicaciones en robótica"]
    ASTAR --> CODE["Código, imagen y vídeo"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,ASTAR section;
    class I,F,H,O,GRID,ROB,CODE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click ASTAR "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a" "Ir a 3.4. Caminos mínimos con A*"
    click I "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#345-intuición-del-algoritmo" "Ir a 3.4.5. Intuición del algoritmo"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#346-función-de-evaluación-fngnh" "Ir a 3.4.6. Función de evaluación"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#348-qué-es-una-heurística" "Ir a 3.4.8. Qué es una heurística"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3413-conjuntos-abierto-y-cerrado" "Ir a 3.4.13. Conjuntos abierto y cerrado"
    click GRID "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3418-a-sobre-una-cuadrícula" "Ir a 3.4.18. A* sobre una cuadrícula"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3425-aplicaciones-en-robótica" "Ir a 3.4.25. Aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3427-código-del-apartado" "Ir a 3.4.27. Código del apartado"
```

---

### 3.4.2. Objetivo del apartado

El objetivo de este apartado es comprender cómo A\* utiliza una heurística para buscar caminos mínimos de forma dirigida.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué diferencia existe entre `g(n)`, `h(n)` y `f(n)`?
- ¿Qué significa que una heurística sea admisible?
- ¿Qué significa que una heurística sea consistente?
- ¿Por qué A\* puede explorar menos nodos que Dijkstra?
- ¿Qué ocurre cuando `h(n) = 0`?
- ¿Qué ocurre cuando la heurística sobreestima?
- ¿Qué son los conjuntos abierto y cerrado?
- ¿Cómo se relajan las aristas en A\*?
- ¿Cómo se reconstruye el camino final?
- ¿Qué heurística conviene utilizar en una cuadrícula?
- ¿Cómo influyen los movimientos diagonales?
- ¿Cómo se aplica A\* a navegación robótica?
- ¿Qué relación existe entre mapas de ocupación, costes y heurísticas?

A\* continúa directamente desde Dijkstra. Ambos algoritmos almacenan costes, predecesores y una cola de prioridad, pero A\* cambia el criterio utilizado para decidir qué vértice explorar a continuación.

---

### 3.4.3. Motivación: dirigir la búsqueda hacia el objetivo

Dijkstra expande la búsqueda desde el origen en todas las direcciones según el coste acumulado.

Esto resulta adecuado cuando:

- se necesitan las distancias hacia todos los vértices;
- no existe una estimación del destino;
- el objetivo puede cambiar;
- no se dispone de información geométrica.

Sin embargo, cuando existe un destino concreto y se conoce aproximadamente dónde está, puede utilizarse esa información para evitar explorar regiones poco prometedoras.

Imagina un mapa de cuadrícula:

```text
S . . . . . .
. # # # . # .
. . . # . # .
# # . # . . .
. . . . # . G
```

donde:

- `S` es el inicio;
- `G` es el objetivo;
- `#` representa un obstáculo;
- `.` representa una celda transitable.

Dijkstra estudia celdas por coste creciente desde `S`.

A\* también respeta el coste recorrido, pero favorece las celdas que parecen acercarse a `G`.

> La heurística no sustituye al coste real. Sirve para ordenar la exploración.

---

### 3.4.4. Qué problema resuelve A*

A\* busca un camino mínimo entre:

```text
origen → objetivo
```

sobre un grafo ponderado cuyos costes de transición son normalmente no negativos.

El problema puede expresarse mediante:

```text
G = (V, E, w)
```

donde:

- `V` es el conjunto de estados o vértices;
- `E` es el conjunto de transiciones;
- `w(u, v)` es el coste de pasar de `u` a `v`;
- `s` es el origen;
- `t` es el objetivo.

A\* calcula una secuencia:

```text
s = v₀, v₁, ..., vₖ = t
```

que minimiza:

```text
w(v₀, v₁) + w(v₁, v₂) + ... + w(vₖ₋₁, vₖ)
```

La diferencia respecto a Dijkstra no está en la definición del camino óptimo, sino en el orden utilizado para explorar los candidatos.

---

### 3.4.5. Intuición del algoritmo

Supongamos que un robot debe desplazarse desde una habitación hasta otra.

Para cada posición candidata se pueden hacer dos preguntas:

```text
¿Cuánto me ha costado llegar hasta aquí?
¿Cuánto parece faltar hasta el objetivo?
```

A\* suma ambas cantidades.

Ejemplo:

| Nodo | Coste recorrido `g` | Estimación restante `h` | Evaluación `f` |
|---|---:|---:|---:|
| A | 4 | 7 | 11 |
| B | 6 | 3 | 9 |
| C | 2 | 10 | 12 |

Aunque `C` tiene el menor coste recorrido, `B` parece ofrecer la mejor solución completa porque:

```text
f(B) = 6 + 3 = 9
```

A\* seleccionará primero `B`.

La selección no significa que el camino por `B` sea ya definitivo. Significa que, con la información disponible, es el candidato más prometedor.

---

### 3.4.6. Función de evaluación: `f(n) = g(n) + h(n)`

La función central de A\* es:

```text
f(n) = g(n) + h(n)
```

#### Coste acumulado `g(n)`

Representa el coste real del mejor camino conocido desde el origen hasta `n`.

Ejemplo:

```text
S → A → B → n
```

con pesos:

```text
2 + 4 + 1
```

produce:

```text
g(n) = 7
```

#### Heurística `h(n)`

Estima el coste mínimo que queda desde `n` hasta el objetivo.

Ejemplo:

```text
h(n) = distancia geométrica entre n y el objetivo
```

#### Coste total estimado `f(n)`

Combina ambas cantidades:

```text
f(n) = coste recorrido + coste restante estimado
```

A\* utiliza `f(n)` como prioridad en la cola.

---

### 3.4.7. Diferencia entre coste real y estimación

`g(n)` y `h(n)` tienen naturalezas distintas.

| Valor | Tipo de información | ¿Es exacto? |
|---|---|---|
| `g(n)` | Coste del mejor camino conocido desde el origen | Exacto para ese camino conocido |
| `h(n)` | Estimación del coste restante | Puede ser aproximado |
| `f(n)` | Coste estimado de una solución completa | Depende de la heurística |

La heurística no necesita predecir exactamente el camino real.

Solo debe proporcionar una orientación útil.

Ejemplo:

```text
Distancia real restante = 12
Heurística = 9
```

La estimación no es exacta, pero puede seguir siendo válida y útil.

---

### 3.4.8. Qué es una heurística

Una **heurística** es una función:

```text
h(n)
```

que estima el coste desde un estado `n` hasta el objetivo.

Una buena heurística debería:

- ser rápida de calcular;
- aproximarse al coste real;
- no ignorar por completo la dirección del objetivo;
- cumplir las condiciones necesarias para mantener la optimalidad;
- adaptarse al tipo de movimientos permitidos.

Ejemplos:

- distancia Manhattan;
- distancia euclídea;
- distancia de Chebyshev;
- distancia octil;
- distancia en línea recta entre posiciones;
- número mínimo de acciones pendientes;
- coste mínimo relajado de una tarea.

La heurística depende del problema. No existe una única función adecuada para todos los grafos.

---

### 3.4.9. Heurística admisible

Una heurística es **admisible** si nunca sobreestima el coste óptimo real restante.

Formalmente:

```text
h(n) ≤ h*(n)
```

donde:

- `h(n)` es la estimación;
- `h*(n)` es el coste real mínimo desde `n` hasta el objetivo.

Ejemplo:

```text
Coste real restante = 10
```

Son admisibles:

```text
h(n) = 0
h(n) = 6
h(n) = 10
```

No es admisible:

```text
h(n) = 14
```

Una heurística admisible puede ser optimista, pero no debe ser pesimista en exceso.

> **Interpretación:**  
> La heurística puede creer que el objetivo está más cerca de lo que realmente está, pero no debería afirmar que está más lejos que el coste mínimo real.

---

### 3.4.10. Heurística consistente

Una heurística es **consistente** o **monótona** si para cada arista `n → m` cumple:

```text
h(n) ≤ coste(n, m) + h(m)
```

También se exige normalmente:

```text
h(objetivo) = 0
```

Esta condición es una versión de la desigualdad triangular.

La consistencia implica que los valores:

```text
f(n) = g(n) + h(n)
```

no disminuyen a lo largo de un camino.

Con una heurística consistente, cuando un nodo se extrae de la cola con la mejor prioridad puede cerrarse sin necesidad de reabrirlo en la implementación estándar.

Toda heurística consistente es admisible, aunque la relación inversa requiere matices según el espacio de búsqueda.

---

### 3.4.11. Heurística nula y relación con Dijkstra

Si se utiliza:

```text
h(n) = 0
```

para todos los vértices, entonces:

```text
f(n) = g(n)
```

A\* selecciona el nodo con menor coste acumulado.

Este comportamiento coincide con Dijkstra.

Por tanto:

> Dijkstra puede interpretarse como un caso particular de A\* con heurística nula.

Esta relación permite entender A\* como una ampliación de Dijkstra:

```text
Dijkstra: prioridad = g(n)
A*:       prioridad = g(n) + h(n)
```

---

### 3.4.12. Heurística perfecta

Una heurística perfecta cumpliría:

```text
h(n) = coste real mínimo desde n hasta el objetivo
```

En ese caso, A\* conocería exactamente qué alternativas pueden formar parte del camino óptimo.

La búsqueda sería extremadamente eficiente.

Sin embargo, calcular esa heurística suele requerir resolver previamente el mismo problema de caminos mínimos.

Por tanto, en la práctica se busca un equilibrio:

```text
heurística barata + suficientemente informativa
```

Una heurística demasiado débil explora muchos nodos.

Una heurística muy precisa pero costosa puede consumir más tiempo que el que ahorra.

---

### 3.4.13. Conjuntos abierto y cerrado

A\* suele organizar los vértices mediante dos conjuntos conceptuales.

#### Conjunto abierto

Contiene los vértices descubiertos que todavía pueden ser seleccionados.

Normalmente se implementa con una cola de prioridad.

Cada entrada puede contener:

```text
(f, h, vértice)
```

o:

```text
(f, g, vértice)
```

#### Conjunto cerrado

Contiene los vértices ya procesados o expandidos.

Su función es evitar repetir trabajo innecesariamente.

Los estados típicos son:

| Estado | Significado |
|---|---|
| No descubierto | Todavía no se ha generado |
| Abierto | Está pendiente de expansión |
| Actual | Se está procesando |
| Cerrado | Ya fue expandido |

Con heurísticas inconsistentes puede ser necesario reabrir nodos cerrados si aparece un camino mejor.

---

### 3.4.14. Cola de prioridad

La cola de prioridad ordena los candidatos mediante `f(n)`.

Una entrada puede tener esta forma:

```text
(f, h, nodo)
```

Ejemplo:

```text
(12, 5, A)
(9, 2, B)
(11, 6, C)
```

Se extrae primero:

```text
(9, 2, B)
```

porque presenta el menor valor de `f`.

Cuando dos nodos tienen el mismo `f`, puede aplicarse un criterio de desempate:

- menor `h`;
- mayor `g`;
- orden alfabético;
- orden de inserción.

El criterio de desempate puede cambiar el número de nodos explorados, aunque no debería alterar el coste óptimo si se mantienen las condiciones del algoritmo.

---

### 3.4.15. Relajación de aristas en A*

A\* utiliza una relajación similar a Dijkstra.

Para una arista:

```text
actual → vecino
```

se calcula:

```text
g_candidato = g(actual) + coste(actual, vecino)
```

Si:

```text
g_candidato < g(vecino)
```

se actualiza:

```text
g(vecino) = g_candidato
predecesor(vecino) = actual
```

Después se calcula:

```text
h(vecino)
f(vecino) = g(vecino) + h(vecino)
```

y se inserta o actualiza el vecino en la cola de prioridad.

La heurística no modifica el coste real acumulado. Solo influye en el orden de selección.

---

### 3.4.16. Pseudocódigo de A*

```text
A_STAR(grafo, origen, objetivo):

    para cada nodo:
        g[nodo] = infinito
        predecesor[nodo] = ninguno

    g[origen] = 0
    f[origen] = h(origen)

    insertar origen en la cola de prioridad

    mientras la cola no esté vacía:

        actual = extraer nodo con menor f

        si actual es el objetivo:
            reconstruir y devolver camino

        marcar actual como cerrado

        para cada vecino de actual:

            coste_candidato =
                g[actual] + coste(actual, vecino)

            si coste_candidato < g[vecino]:

                predecesor[vecino] = actual
                g[vecino] = coste_candidato
                f[vecino] = g[vecino] + h(vecino)

                insertar o actualizar vecino

    devolver que no existe camino
```

En implementaciones con montículo puede insertarse una nueva entrada cuando mejora el coste y descartar posteriormente las entradas antiguas.

---

### 3.4.17. Ejemplo conceptual paso a paso

Supongamos:

```text
S --2-- A --2-- G
 \      |
  3     1
   \    |
     B--1
```

Objetivo:

```text
G
```

Valores iniciales:

```text
g(S) = 0
g(resto) = ∞
```

Supongamos:

```text
h(S) = 4
h(A) = 2
h(B) = 2
h(G) = 0
```

#### Estado inicial

```text
f(S) = 0 + 4 = 4
```

#### Expandir S

Hacia `A`:

```text
g(A) = 2
f(A) = 2 + 2 = 4
```

Hacia `B`:

```text
g(B) = 3
f(B) = 3 + 2 = 5
```

Se selecciona `A`.

#### Expandir A

Hacia `G`:

```text
g(G) = 2 + 2 = 4
f(G) = 4 + 0 = 4
```

Hacia `B`:

```text
g_candidato(B) = 2 + 1 = 3
```

Empata con el coste ya conocido.

Se selecciona `G`.

Camino:

```text
S → A → G
```

Coste:

```text
4
```

---

### 3.4.18. A* sobre una cuadrícula

Una cuadrícula puede transformarse en un grafo.

Cada celda transitable es un vértice.

Las aristas conectan celdas entre las que el robot puede moverse.

Ejemplo de movimiento en cuatro direcciones:

```text
arriba
abajo
izquierda
derecha
```

Una celda `(fila, columna)` puede conectarse con:

```text
(fila - 1, columna)
(fila + 1, columna)
(fila, columna - 1)
(fila, columna + 1)
```

Los obstáculos se excluyen del grafo o se consideran celdas no transitables.

En una cuadrícula uniforme, cada movimiento ortogonal puede tener coste:

```text
1
```

---

### 3.4.19. Movimiento en cuatro y ocho direcciones

#### Cuatro direcciones

Movimientos permitidos:

```text
N, S, E, O
```

Coste habitual:

```text
1
```

Heurística recomendada:

```text
distancia Manhattan
```

#### Ocho direcciones

Añade diagonales:

```text
NE, NO, SE, SO
```

Costes habituales:

```text
movimiento ortogonal = 1
movimiento diagonal = √2
```

Heurísticas recomendadas:

- distancia octil;
- distancia euclídea;
- Chebyshev si todos los movimientos cuestan lo mismo.

La heurística debe corresponder al modelo de movimiento.

---

### 3.4.20. Distancia Manhattan

Para dos celdas:

```text
n = (x₁, y₁)
objetivo = (x₂, y₂)
```

la distancia Manhattan es:

```text
h(n) = |x₁ - x₂| + |y₁ - y₂|
```

Es adecuada cuando:

- solo se permiten movimientos horizontales y verticales;
- cada movimiento tiene coste unitario;
- no se permiten diagonales.

Ejemplo:

```text
n = (2, 3)
objetivo = (7, 8)
```

entonces:

```text
h(n) = |2 - 7| + |3 - 8|
     = 5 + 5
     = 10
```

---

### 3.4.21. Distancia euclídea, Chebyshev y octil

#### Distancia euclídea

```text
h(n) = √((x₁ - x₂)² + (y₁ - y₂)²)
```

Representa la distancia en línea recta.

Es útil en espacios geométricos y movimientos continuos o diagonales.

#### Distancia de Chebyshev

```text
h(n) = max(|x₁ - x₂|, |y₁ - y₂|)
```

Es apropiada cuando se permiten diagonales y todos los movimientos tienen el mismo coste.

#### Distancia octil

Si:

```text
dx = |x₁ - x₂|
dy = |y₁ - y₂|
```

una forma habitual es:

```text
h(n) = max(dx, dy) + (√2 - 1) · min(dx, dy)
```

Es adecuada cuando:

- los movimientos ortogonales cuestan `1`;
- los movimientos diagonales cuestan `√2`.

---

### 3.4.22. Obstáculos y costes del terreno

Una cuadrícula no tiene por qué ser binaria.

Además de:

```text
libre
ocupada
```

puede contener distintos costes.

Ejemplo:

| Tipo de celda | Coste |
|---|---:|
| Suelo libre | 1 |
| Terreno irregular | 3 |
| Zona estrecha | 5 |
| Zona peligrosa | 10 |
| Obstáculo | No transitable |

A\* puede evitar una zona de alto coste aunque el camino geométrico sea más corto.

Esto permite modelar:

- cercanía a obstáculos;
- pendientes;
- rugosidad;
- riesgo;
- consumo energético;
- zonas prohibidas;
- preferencias de navegación.

---

### 3.4.23. Reconstrucción del camino

A\* guarda un predecesor cuando mejora el coste de un vértice:

```text
predecesor[vecino] = actual
```

Cuando se alcanza el objetivo, se recorre la cadena hacia atrás:

```text
objetivo
← predecesor
← predecesor
← ...
← origen
```

Después se invierte.

Pseudocódigo:

```text
camino = []
actual = objetivo

mientras actual exista:
    añadir actual
    actual = predecesor[actual]

invertir camino
```

El camino final contiene las celdas o vértices que debe atravesar el robot.

---

### 3.4.24. Comparación con BFS, DFS, Dijkstra y búsqueda voraz

| Característica | BFS | DFS | Dijkstra | Búsqueda voraz | A* |
|---|---|---|---|---|---|
| Prioridad | Nivel | Profundidad | `g` | `h` | `g + h` |
| Usa pesos | No de forma general | No para optimalidad | Sí | Puede ignorarlos | Sí |
| Usa heurística | No | No | No | Sí | Sí |
| Camino mínimo | En grafos no ponderados | No | Sí | No necesariamente | Sí con condiciones |
| Dirigido al objetivo | Poco | No necesariamente | No | Mucho | Sí |
| Equilibra coste y dirección | No | No | Solo coste | Solo estimación | Sí |

#### A* frente a Dijkstra

```text
Dijkstra: prioridad = g
A*:       prioridad = g + h
```

#### A* frente a búsqueda voraz

```text
Voraz: prioridad = h
A*:    prioridad = g + h
```

La búsqueda voraz puede dirigirse muy rápido hacia el objetivo, pero puede ignorar que la ruta recorrida es costosa.

A\* mantiene el equilibrio entre ambos factores.

---

### 3.4.25. Aplicaciones en robótica

A\* es uno de los algoritmos más conocidos para planificación global en robótica móvil.

| Problema | Vértices | Aristas | Coste | Heurística |
|---|---|---|---|---|
| Grid de ocupación | Celdas libres | Movimientos | Distancia o coste de celda | Manhattan u octil |
| Mapa topológico | Lugares | Pasillos | Tiempo o distancia | Distancia geométrica |
| Roadmap | Configuraciones | Transiciones válidas | Longitud | Distancia al objetivo |
| Manipulación | Configuraciones articulares | Movimientos | Esfuerzo | Distancia en configuración |
| Planificación de tareas | Estados | Acciones | Tiempo o energía | Acciones mínimas restantes |
| Navegación semántica | Habitaciones | Conexiones | Riesgo o preferencia | Distancia aproximada |
| Multi-robot | Estados conjuntos | Movimientos coordinados | Tiempo total | Estimación conjunta |

En robótica móvil, A\* puede utilizar:

```text
g = coste acumulado de desplazamiento
h = distancia estimada al objetivo
```

El resultado es un camino global que después debe convertirse en una trayectoria ejecutable por el controlador.

---

### 3.4.26. A* en mapas de ocupación, ROS2 y Nav2

Un mapa de ocupación representa normalmente el entorno mediante celdas:

```text
libre
ocupada
desconocida
```

Sobre ese mapa puede construirse un **costmap** donde las celdas reciben costes adicionales.

Las zonas cercanas a obstáculos suelen tener mayor coste para que el robot mantenga una distancia de seguridad.

Flujo conceptual:

```text
Mapa o SLAM
    ↓
Mapa de ocupación
    ↓
Costmap
    ↓
Planificador global basado en grafos
    ↓
Camino global
    ↓
Controlador local
```

A\* puede actuar como planificador global sobre la cuadrícula.

Es importante distinguir:

- encontrar una secuencia de celdas;
- generar una trayectoria suave;
- controlar el robot;
- evitar obstáculos dinámicos.

A\* resuelve principalmente el primer problema.

---

### 3.4.27. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `04_caminos_minimos_astar.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/04_caminos_minimos_astar.py)

El script está guardado en:

```text
Grafos/03_algoritmos/04_caminos_minimos_astar.py
```

Este ejemplo utiliza el mismo grafo ponderado, las mismas posiciones, el mismo origen `A` y el mismo destino `L` que el apartado de Dijkstra. De esta forma, la diferencia observada procede del criterio de exploración:

```text
Dijkstra: prioridad = g(n)
A*:       prioridad = f(n) = g(n) + h(n)
```

El script realiza las siguientes tareas:

1. crea el grafo ponderado;
2. define la heurística hacia el destino;
3. comprueba que los pesos sean no negativos;
4. comprueba que la heurística sea completa, no negativa y consistente;
5. mantiene los valores `g`, `h` y `f`;
6. gestiona los conjuntos abierto y cerrado;
7. registra las relajaciones y los predecesores;
8. reconstruye el camino mínimo;
9. compara el resultado con A* y Dijkstra de NetworkX.

En este apartado solo se hace referencia al script que crea el grafo y calcula A\*. El código encargado de mostrar la animación no se incluye.

#### Creación del grafo ponderado

La función `crear_grafo_astar()` crea el mismo grafo utilizado anteriormente con Dijkstra:

```python
def crear_grafo_astar():
    """
    Crea el mismo grafo ponderado utilizado en el ejemplo de Dijkstra.

    Mantener el mismo grafo, los mismos pesos, el mismo origen y el mismo
    destino permite comparar directamente ambos algoritmos.
    """

    grafo = nx.Graph()

    grafo.add_weighted_edges_from([
        ("A", "B", 7),
        ("A", "C", 3),
        ("A", "D", 12),

        ("B", "C", 2),
        ("B", "E", 6),
        ("B", "F", 8),

        ("C", "D", 4),
        ("C", "E", 3),
        ("C", "F", 9),

        ("D", "F", 2),
        ("D", "G", 7),

        ("E", "F", 1),
        ("E", "H", 5),

        ("F", "G", 3),
        ("F", "H", 4),
        ("F", "I", 7),

        ("G", "I", 2),
        ("G", "J", 6),

        ("H", "I", 2),
        ("H", "K", 7),

        ("I", "J", 3),
        ("I", "K", 4),
        ("I", "L", 8),

        ("J", "L", 2),
        ("K", "L", 2),
    ])

    return grafo
```

Cada arista se define mediante:

```text
(origen, destino, peso)
```

Por ejemplo:

```python
("A", "C", 3)
```

representa una conexión no dirigida entre `A` y `C` con coste `3`.

Mantener exactamente el mismo grafo permite comprobar que ambos algoritmos encuentran el mismo coste óptimo, aunque no expanden necesariamente los mismos vértices.

#### Definición de la heurística

La función `obtener_heuristica_astar()` asigna a cada vértice una estimación del coste restante hasta `L`:

```python
def obtener_heuristica_astar():
    """
    Devuelve una heurística admisible y consistente para llegar a L.

    Los valores son estimaciones inferiores del coste restante.
    No representan el coste exacto y no se calculan durante A* mediante
    un algoritmo de caminos mínimos.

    La heurística está preparada para que se observe claramente cómo A*
    prioriza la zona que conduce al objetivo y evita expandir algunos
    vértices que Dijkstra sí procesa.
    """

    return {
        "A": 14,
        "B": 12,
        "C": 12,
        "D": 10,
        "E": 9,
        "F": 8,
        "G": 6,
        "H": 6,
        "I": 4,
        "J": 1,
        "K": 1,
        "L": 0,
    }
```

Los valores cumplen:

```text
h(L) = 0
```

y se utilizan para calcular:

```text
f(n) = g(n) + h(n)
```

La heurística está preparada para orientar la búsqueda hacia el destino sin sustituir el coste real acumulado.

#### Validación de los pesos

La función `validar_pesos_no_negativos()` evita ejecutar esta implementación sobre aristas con pesos negativos:

```python
def validar_pesos_no_negativos(grafo):
    """
    Comprueba que A* no reciba aristas con peso negativo.
    """

    for origen, destino, datos in grafo.edges(data=True):
        peso = datos.get("weight", 1)

        if peso < 0:
            raise ValueError(
                "A* no admite esta implementación con pesos negativos. "
                f"La arista {origen}-{destino} tiene peso {peso}."
            )
```

Si encuentra un peso negativo, el programa genera una excepción antes de iniciar la búsqueda.

#### Validación de la heurística

La función `validar_heuristica_consistente()` comprueba que:

- todos los vértices tengan un valor heurístico;
- ningún valor sea negativo;
- la heurística del destino sea cero;
- se cumpla la condición de consistencia en ambos sentidos de cada arista.

```python
def validar_heuristica_consistente(
    grafo,
    heuristica,
    destino,
):
    """
    Comprueba que la heurística sea no negativa, completa y consistente.

    En un grafo no dirigido se comprueban ambos sentidos de cada arista:

        h(u) <= coste(u, v) + h(v)
        h(v) <= coste(u, v) + h(u)
    """

    if destino not in heuristica:
        raise ValueError(
            f"No existe valor heurístico para el destino {destino!r}."
        )

    if heuristica[destino] != 0:
        raise ValueError(
            "La heurística del destino debe ser igual a cero."
        )

    for nodo in grafo.nodes():
        if nodo not in heuristica:
            raise ValueError(
                f"Falta la heurística del vértice {nodo!r}."
            )

        if heuristica[nodo] < 0:
            raise ValueError(
                f"La heurística de {nodo!r} no puede ser negativa."
            )

    for origen, destino_arista, datos in grafo.edges(data=True):
        peso = datos.get("weight", 1)

        if heuristica[origen] > peso + heuristica[destino_arista]:
            raise ValueError(
                "La heurística no es consistente en la arista "
                f"{origen}-{destino_arista}."
            )

        if heuristica[destino_arista] > peso + heuristica[origen]:
            raise ValueError(
                "La heurística no es consistente en la arista "
                f"{destino_arista}-{origen}."
            )
```

La condición comprobada es:

```text
h(u) ≤ coste(u, v) + h(v)
```

Como el grafo es no dirigido, también se comprueba la desigualdad en sentido contrario.

Esta validación permite cerrar los vértices sin tener que reabrirlos posteriormente en esta implementación.

#### Cola visible de A*

El montículo interno puede conservar entradas antiguas cuando un vértice recibe una prioridad mejor. Para la animación se construye una cola limpia que contiene únicamente el mejor valor actual de cada vértice abierto:

```python
def crear_cola_visible(
    open_nodes,
    f_scores,
    h_scores,
):
    """
    Construye una versión limpia de la cola para la animación.

    El montículo interno puede contener entradas antiguas. La cola visual
    muestra solamente el mejor valor actual de cada vértice abierto.
    """

    return sorted(
        (
            f_scores[nodo],
            h_scores[nodo],
            nodo,
        )
        for nodo in open_nodes
    )
```

Cada elemento de la cola visual tiene la forma:

```text
(f, h, vértice)
```

El valor `f` actúa como prioridad principal. El valor `h` se utiliza como criterio de desempate.

#### Registro de estados

La función `crear_estado_astar()` guarda una copia independiente del estado del algoritmo:

```python
def crear_estado_astar(
    current,
    g_scores,
    h_scores,
    f_scores,
    predecessors,
    open_nodes,
    closed_nodes,
    message,
    active_edge=None,
    action=None,
    candidate_g=None,
    candidate_f=None,
    old_g=None,
    edge_weight=None,
    final_path=None,
):
    """
    Crea una copia independiente del estado actual de A*.
    """

    return {
        "current": current,
        "g_scores": dict(g_scores),
        "h_scores": dict(h_scores),
        "f_scores": dict(f_scores),
        "predecessors": dict(predecessors),
        "open_nodes": set(open_nodes),
        "closed_nodes": set(closed_nodes),
        "priority_queue": crear_cola_visible(
            open_nodes=open_nodes,
            f_scores=f_scores,
            h_scores=h_scores,
        ),
        "active_edge": active_edge,
        "action": action,
        "candidate_g": candidate_g,
        "candidate_f": candidate_f,
        "old_g": old_g,
        "edge_weight": edge_weight,
        "final_path": list(final_path or []),
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `current` | Vértice seleccionado en el paso actual |
| `g_scores` | Coste real acumulado desde el origen |
| `h_scores` | Estimación restante hasta el objetivo |
| `f_scores` | Prioridad total `g + h` |
| `predecessors` | Mejor predecesor conocido |
| `open_nodes` | Vértices descubiertos pendientes de expansión |
| `closed_nodes` | Vértices ya expandidos |
| `priority_queue` | Cola visible ordenada por prioridad |
| `active_edge` | Arista examinada |
| `action` | Tipo de operación realizada |
| `candidate_g` | Nuevo coste acumulado candidato |
| `candidate_f` | Nueva prioridad candidata |
| `old_g` | Coste anterior del vecino |
| `edge_weight` | Peso de la arista examinada |
| `final_path` | Camino mínimo reconstruido |
| `message` | Explicación del paso |

Las copias impiden que los estados antiguos cambien cuando el algoritmo continúa modificando sus estructuras.

#### Reconstrucción del camino

La función `reconstruir_camino()` sigue los predecesores desde el destino hasta el origen:

```python
def reconstruir_camino(predecesores, origen, destino):
    """
    Reconstruye el camino siguiendo los predecesores hacia atrás.
    """

    if origen == destino:
        return [origen]

    if predecesores.get(destino) is None:
        return []

    camino_inverso = []
    actual = destino

    while actual is not None:
        camino_inverso.append(actual)

        if actual == origen:
            break

        actual = predecesores.get(actual)

    if not camino_inverso or camino_inverso[-1] != origen:
        return []

    return list(reversed(camino_inverso))
```

Primero genera el camino en sentido inverso:

```text
L ← J ← I ← G ← F ← E ← C ← A
```

Después invierte la lista:

```text
A → C → E → F → G → I → J → L
```

Si el destino no tiene un predecesor válido, devuelve una lista vacía.

#### Ejecución de A* paso a paso

La función principal del apartado es `ejecutar_astar_por_pasos()`:

```python
def ejecutar_astar_por_pasos(
    grafo,
    origen,
    destino,
    heuristica,
):
    """
    Ejecuta A* y registra selecciones, relajaciones y cambios de estado.

    La prioridad utilizada es:

        f(n) = g(n) + h(n)

    Para desempatar se utiliza primero el menor valor de h. Esto favorece
    al vértice que parece estar más cerca del objetivo.
    """

    if origen not in grafo:
        raise ValueError(f"El origen {origen!r} no existe en el grafo.")

    if destino not in grafo:
        raise ValueError(f"El destino {destino!r} no existe en el grafo.")

    validar_pesos_no_negativos(grafo)
    validar_heuristica_consistente(
        grafo=grafo,
        heuristica=heuristica,
        destino=destino,
    )

    g_scores = {
        nodo: float("inf")
        for nodo in grafo.nodes()
    }

    h_scores = {
        nodo: heuristica[nodo]
        for nodo in grafo.nodes()
    }

    f_scores = {
        nodo: float("inf")
        for nodo in grafo.nodes()
    }

    predecesores = {
        nodo: None
        for nodo in grafo.nodes()
    }

    g_scores[origen] = 0
    f_scores[origen] = h_scores[origen]

    # Entradas: (f, h, vértice)
    cola_prioridad = [
        (
            f_scores[origen],
            h_scores[origen],
            origen,
        )
    ]

    abiertos = {origen}
    cerrados = set()
    orden_expansion = []
    estados = []

    estados.append(
        crear_estado_astar(
            current=None,
            g_scores=g_scores,
            h_scores=h_scores,
            f_scores=f_scores,
            predecessors=predecesores,
            open_nodes=abiertos,
            closed_nodes=cerrados,
            action="initial",
            message=(
                f"Inicialización: g({origen}) = 0, "
                f"h({origen}) = {h_scores[origen]} y "
                f"f({origen}) = {f_scores[origen]}."
            ),
        )
    )

    camino_minimo = []

    while cola_prioridad:
        f_extraido, h_extraido, actual = heapq.heappop(
            cola_prioridad
        )

        # Descarta entradas antiguas del montículo.
        if (
            actual in cerrados
            or f_extraido != f_scores[actual]
            or h_extraido != h_scores[actual]
        ):
            estados.append(
                crear_estado_astar(
                    current=actual,
                    g_scores=g_scores,
                    h_scores=h_scores,
                    f_scores=f_scores,
                    predecessors=predecesores,
                    open_nodes=abiertos,
                    closed_nodes=cerrados,
                    action="stale",
                    message=(
                        f"Se descarta una entrada antigua de {actual}; "
                        "ya no representa sus mejores valores g y f."
                    ),
                )
            )
            continue

        abiertos.discard(actual)
        cerrados.add(actual)
        orden_expansion.append(actual)

        estados.append(
            crear_estado_astar(
                current=actual,
                g_scores=g_scores,
                h_scores=h_scores,
                f_scores=f_scores,
                predecessors=predecesores,
                open_nodes=abiertos,
                closed_nodes=cerrados,
                action="select",
                message=(
                    f"{actual} tiene la menor prioridad: "
                    f"f={f_scores[actual]} = "
                    f"g={g_scores[actual]} + h={h_scores[actual]}. "
                    "Pasa al conjunto cerrado."
                ),
            )
        )

        if actual == destino:
            camino_minimo = reconstruir_camino(
                predecesores=predecesores,
                origen=origen,
                destino=destino,
            )
            break

        for vecino in sorted(grafo.neighbors(actual)):
            peso = grafo[actual][vecino].get("weight", 1)

            if vecino in cerrados:
                estados.append(
                    crear_estado_astar(
                        current=actual,
                        g_scores=g_scores,
                        h_scores=h_scores,
                        f_scores=f_scores,
                        predecessors=predecesores,
                        open_nodes=abiertos,
                        closed_nodes=cerrados,
                        active_edge=(actual, vecino),
                        action="already_closed",
                        edge_weight=peso,
                        message=(
                            f"{vecino} ya pertenece al conjunto cerrado. "
                            f"La arista {actual}-{vecino} no se relaja."
                        ),
                    )
                )
                continue

            old_g = g_scores[vecino]
            candidate_g = g_scores[actual] + peso
            candidate_f = candidate_g + h_scores[vecino]

            if candidate_g < old_g:
                g_scores[vecino] = candidate_g
                f_scores[vecino] = candidate_f
                predecesores[vecino] = actual

                abiertos.add(vecino)

                heapq.heappush(
                    cola_prioridad,
                    (
                        candidate_f,
                        h_scores[vecino],
                        vecino,
                    ),
                )

                estados.append(
                    crear_estado_astar(
                        current=actual,
                        g_scores=g_scores,
                        h_scores=h_scores,
                        f_scores=f_scores,
                        predecessors=predecesores,
                        open_nodes=abiertos,
                        closed_nodes=cerrados,
                        active_edge=(actual, vecino),
                        action="improvement",
                        candidate_g=candidate_g,
                        candidate_f=candidate_f,
                        old_g=old_g,
                        edge_weight=peso,
                        message=(
                            f"Mejora para {vecino}: "
                            f"g pasa de {old_g} a {candidate_g}, "
                            f"f pasa a {candidate_f} y su "
                            f"predecesor pasa a ser {actual}."
                        ),
                    )
                )
            else:
                estados.append(
                    crear_estado_astar(
                        current=actual,
                        g_scores=g_scores,
                        h_scores=h_scores,
                        f_scores=f_scores,
                        predecessors=predecesores,
                        open_nodes=abiertos,
                        closed_nodes=cerrados,
                        active_edge=(actual, vecino),
                        action="no_improvement",
                        candidate_g=candidate_g,
                        candidate_f=candidate_f,
                        old_g=old_g,
                        edge_weight=peso,
                        message=(
                            f"La ruta hacia {vecino} pasando por {actual} "
                            f"produciría g={candidate_g} y f={candidate_f}; "
                            f"no mejora su g actual ({old_g})."
                        ),
                    )
                )

    if camino_minimo:
        final_message = (
            f"A* ha alcanzado {destino}. Se detiene tras cerrar "
            f"{len(cerrados)} de {grafo.number_of_nodes()} vértices. "
            f"Quedan {len(abiertos)} candidatos abiertos que no fue "
            "necesario expandir."
        )
    else:
        final_message = (
            "A* ha terminado sin encontrar un camino hasta el objetivo."
        )

    estados.append(
        crear_estado_astar(
            current=None,
            g_scores=g_scores,
            h_scores=h_scores,
            f_scores=f_scores,
            predecessors=predecesores,
            open_nodes=abiertos,
            closed_nodes=cerrados,
            action="finished",
            final_path=camino_minimo,
            message=final_message,
        )
    )

    return {
        "states": estados,
        "g_scores": g_scores,
        "h_scores": h_scores,
        "f_scores": f_scores,
        "predecessors": predecesores,
        "open_nodes": abiertos,
        "closed_nodes": cerrados,
        "expansion_order": orden_expansion,
        "path": camino_minimo,
        "path_cost": g_scores[destino],
    }
```

La inicialización establece:

```python
g_scores[origen] = 0
f_scores[origen] = h_scores[origen]
```

La cola almacena tuplas:

```text
(f, h, vértice)
```

En cada iteración se extrae el candidato con menor prioridad:

```python
f_extraido, h_extraido, actual = heapq.heappop(
    cola_prioridad
)
```

Las entradas antiguas se descartan cuando ya no coinciden con los mejores valores conocidos:

```python
if (
    actual in cerrados
    or f_extraido != f_scores[actual]
    or h_extraido != h_scores[actual]
):
    continue
```

Cuando la entrada es válida, el vértice sale del conjunto abierto y pasa al cerrado:

```python
abiertos.discard(actual)
cerrados.add(actual)
```

Para cada vecino se calcula:

```python
candidate_g = g_scores[actual] + peso
candidate_f = candidate_g + h_scores[vecino]
```

Si el nuevo `g` es menor:

```python
if candidate_g < old_g:
```

se actualizan:

```python
g_scores[vecino] = candidate_g
f_scores[vecino] = candidate_f
predecesores[vecino] = actual
```

y se introduce una nueva entrada en la cola.

El algoritmo termina cuando el objetivo `L` es extraído como mejor candidato y pasa al conjunto cerrado. No necesita expandir todos los vértices del grafo.

La función devuelve:

- todos los estados de la animación;
- valores finales conocidos de `g`, `h` y `f`;
- predecesores;
- conjuntos abierto y cerrado;
- orden de expansión;
- camino mínimo;
- coste total.

#### Comprobación con NetworkX

La implementación manual se compara con A* y Dijkstra de NetworkX:

```python
def comprobar_con_networkx(
    grafo,
    origen,
    destino,
    heuristica,
    resultado,
):
    """
    Compara la implementación manual con A* y Dijkstra de NetworkX.
    """

    def funcion_heuristica(nodo_actual, nodo_objetivo):
        _ = nodo_objetivo
        return heuristica[nodo_actual]

    camino_astar_networkx = nx.astar_path(
        grafo,
        source=origen,
        target=destino,
        heuristic=funcion_heuristica,
        weight="weight",
    )

    coste_astar_networkx = nx.path_weight(
        grafo,
        camino_astar_networkx,
        weight="weight",
    )

    camino_dijkstra_networkx = nx.dijkstra_path(
        grafo,
        source=origen,
        target=destino,
        weight="weight",
    )

    coste_dijkstra_networkx = nx.dijkstra_path_length(
        grafo,
        source=origen,
        target=destino,
        weight="weight",
    )

    return {
        "astar_path_match": (
            resultado["path"] == camino_astar_networkx
        ),
        "astar_cost_match": (
            resultado["path_cost"] == coste_astar_networkx
        ),
        "dijkstra_path_match": (
            resultado["path"] == camino_dijkstra_networkx
        ),
        "dijkstra_cost_match": (
            resultado["path_cost"] == coste_dijkstra_networkx
        ),
        "networkx_astar_path": camino_astar_networkx,
        "networkx_dijkstra_path": camino_dijkstra_networkx,
    }
```

Se verifican cuatro resultados:

```text
Camino calculado por A*
Coste calculado por A*
Camino mínimo calculado por Dijkstra
Coste mínimo calculado por Dijkstra
```

La comparación con Dijkstra confirma que la heurística cambia el orden de exploración, pero no el coste óptimo obtenido.

> **Idea clave:**  
> A* conserva el coste real `g`, añade la estimación `h` y utiliza `f = g + h` para decidir qué candidato parece conducir de forma más prometedora al objetivo.

---

### 3.4.28. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `04_caminos_minimos_astar.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/04_caminos_minimos_astar.png)

![Estado final del algoritmo A*](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/04_caminos_minimos_astar.png)

La imagen utiliza la misma distribución visual que Dijkstra para facilitar la comparación.

A la izquierda aparecen las tarjetas con:

```text
g = coste real acumulado
h = estimación restante
f = g + h
pred = predecesor
```

Los estados se diferencian mediante:

```text
Gris       → vértice no descubierto
Amarillo   → conjunto abierto
Azul       → conjunto cerrado
Borde rojo → vértice actual
```

A* expande los vértices en este orden:

```text
A → C → E → F → G → I → J → L
```

El camino mínimo coincide con el orden de expansión del ejemplo:

```text
A → C → E → F → G → I → J → L
```

y su coste total es:

```text
17
```

Los vértices cerrados al terminar son:

```text
A, C, E, F, G, I, J, L
```

Los siguientes candidatos permanecen en el conjunto abierto:

```text
B, D, H, K
```

Estos cuatro vértices tienen valores conocidos de `g`, `h`, `f` y predecesor, pero no fue necesario expandirlos porque `L` fue seleccionado antes como mejor candidato.

| Vértice | g | h | f | Predecesor | Estado final |
|---|---:|---:|---:|---|---|
| A | 0 | 14 | 14 | — | Cerrado |
| B | 5 | 12 | 17 | C | Abierto |
| C | 3 | 12 | 15 | A | Cerrado |
| D | 7 | 10 | 17 | C | Abierto |
| E | 6 | 9 | 15 | C | Cerrado |
| F | 7 | 8 | 15 | E | Cerrado |
| G | 10 | 6 | 16 | F | Cerrado |
| H | 11 | 6 | 17 | E | Abierto |
| I | 12 | 4 | 16 | G | Cerrado |
| J | 15 | 1 | 16 | I | Cerrado |
| K | 16 | 1 | 17 | I | Abierto |
| L | 17 | 0 | 17 | J | Cerrado |

Las aristas verdes representan el árbol de predecesores conocido y las aristas rojas resaltan el camino mínimo final.

Debajo del grafo permanece visible la cola de prioridad. A diferencia del estado final de Dijkstra, no tiene por qué estar vacía: A* puede detenerse al cerrar el objetivo aunque todavía existan alternativas abiertas que ya no sea necesario explorar.

> **Comparación visual:**  
> Dijkstra procesa todos los vértices del ejemplo para obtener sus distancias definitivas. A* utiliza la heurística para llegar a `L` después de cerrar ocho de los doce vértices.

---

### 3.4.29. Vídeo o demostración visual

[04_caminos_minimos_astar.webm](https://github.com/user-attachments/assets/bbfbbd9b-fe09-4228-a69b-c72518a44b9a)

El vídeo muestra la ejecución completa desde la inicialización hasta el resaltado del camino mínimo.

Durante la animación se observa:

1. la asignación de `g(A) = 0`;
2. el cálculo inicial de `h(A)` y `f(A)`;
3. la introducción de `A` en el conjunto abierto;
4. la extracción del candidato con menor `f`;
5. el paso del vértice actual al conjunto cerrado;
6. la relajación de cada arista;
7. el cálculo de un nuevo `g` candidato;
8. el cálculo de `f = g + h`;
9. la actualización de predecesores;
10. la incorporación de nuevos vértices al conjunto abierto;
11. el descarte de entradas antiguas;
12. la evolución de la cola de prioridad;
13. la selección progresiva de vértices orientados hacia `L`;
14. la llegada al objetivo;
15. la reconstrucción del camino mínimo.

Las tarjetas permiten seguir simultáneamente:

```text
g actual
h del vértice
f actual
predecesor
estado abierto o cerrado
```

La cola de prioridad situada debajo del grafo muestra elementos con la forma:

```text
(f, h, vértice)
```

El menor `f` aparece como siguiente candidato. Cuando existe un empate, el menor valor de `h` favorece el vértice estimado como más cercano al destino.

La comparación con Dijkstra puede observarse directamente:

```text
Dijkstra ordena por g
A* ordena por g + h
```

Ambos obtienen:

```text
A → C → E → F → G → I → J → L
```

con coste:

```text
17
```

pero A* no necesita cerrar `B`, `D`, `H` ni `K`.

Al finalizar el vídeo:

- `L` pertenece al conjunto cerrado;
- el camino mínimo aparece resaltado;
- ocho vértices están cerrados;
- cuatro candidatos permanecen abiertos;
- las tarjetas conservan los últimos valores conocidos;
- la cola muestra las alternativas que ya no fue necesario expandir.

> **Idea visual principal:**  
> A* no cambia la definición del camino óptimo. Cambia el orden de búsqueda para concentrar la exploración en las alternativas que combinan un coste acumulado bajo con una buena estimación hacia el objetivo.

---

### 3.4.30. Complejidad y consumo de memoria

La complejidad de A\* depende de:

- el número de estados;
- el número de aristas;
- la calidad de la heurística;
- la estructura de la cola de prioridad;
- el factor de ramificación;
- la profundidad de la solución.

En el peor caso, A\* puede explorar una parte muy grande del grafo.

Con una cola de prioridad, cada inserción o extracción requiere normalmente:

```text
O(log V)
```

Sin embargo, no existe una única expresión sencilla que describa su comportamiento práctico en todos los espacios.

La memoria puede ser una limitación importante porque A\* almacena:

- nodos abiertos;
- nodos cerrados;
- costes `g`;
- valores heurísticos;
- predecesores;
- entradas de la cola.

En mapas grandes, el consumo de memoria puede ser considerable.

---

### 3.4.31. Variantes de A*

Existen numerosas variantes.

#### Weighted A*

Utiliza:

```text
f(n) = g(n) + w · h(n)
```

con:

```text
w > 1
```

Aumenta la influencia de la heurística.

Puede explorar menos nodos, pero normalmente pierde la garantía de optimalidad exacta.

#### IDA*

Combina ideas de A\* y profundización iterativa.

Reduce el consumo de memoria a cambio de repetir exploraciones.

#### Theta*

Permite caminos con segmentos que no siguen estrictamente las aristas de la cuadrícula, siempre que exista línea de visión.

#### D* y D* Lite

Están diseñados para replantear rutas cuando cambian los costes o aparecen obstáculos.

Son relevantes en robótica móvil y entornos parcialmente conocidos.

---

### 3.4.32. Errores comunes

| Error | Consecuencia |
|---|---|
| Usar una heurística que sobreestima | Puede perderse la optimalidad |
| Elegir una heurística incompatible con los movimientos | Se guía incorrectamente la búsqueda |
| Confundir `g`, `h` y `f` | La prioridad queda mal calculada |
| Actualizar `f` pero no `g` | Los costes acumulados son incorrectos |
| No actualizar el predecesor | No puede reconstruirse la ruta |
| Cerrar un nodo demasiado pronto | Puede bloquear una ruta mejor |
| No contemplar reaperturas con heurística inconsistente | Puede obtenerse un resultado incorrecto |
| Tratar obstáculos como celdas normales | El camino atraviesa zonas prohibidas |
| Permitir diagonales a través de esquinas bloqueadas | Se genera un movimiento físicamente inválido |
| Usar Manhattan con diagonales sin analizar el coste | La heurística puede no representar el modelo |
| Detenerse al descubrir el objetivo | Su coste podría no ser definitivo |
| No descartar entradas antiguas del montículo | Se procesan estados obsoletos |
| Confundir camino de celdas con trayectoria ejecutable | El robot puede recibir una ruta poco suave |
| Ignorar el tamaño físico del robot | El camino puede rozar obstáculos |
| No inflar obstáculos | Se planifica demasiado cerca de las paredes |

Regla práctica:

> La heurística debe ser coherente con el modelo de movimiento y con los costes utilizados en las aristas.

---

### 3.4.33. Relación con SLAM y navegación

A\* y SLAM resuelven problemas diferentes.

#### SLAM

Estima:

- la trayectoria del robot;
- el mapa;
- las relaciones entre poses y observaciones.

#### A*

Calcula:

- una ruta desde un origen;
- hasta un objetivo;
- sobre un mapa o grafo ya disponible.

Flujo conceptual:

```text
Sensores
    ↓
SLAM estima mapa y pose
    ↓
Se genera mapa de ocupación o costmap
    ↓
A* calcula un camino global
    ↓
El controlador ejecuta el camino
```

Si el mapa cambia, puede ser necesario volver a ejecutar A\* o utilizar un algoritmo incremental.

> SLAM responde “¿dónde estoy y cómo es el entorno?”.  
> A\* responde “¿por dónde debería ir hasta el objetivo?”.

---

### 3.4.34. Resumen del apartado

Ideas principales:

- A\* encuentra caminos mínimos utilizando coste y heurística.
- Su función de evaluación es `f(n) = g(n) + h(n)`.
- `g(n)` representa el coste real acumulado.
- `h(n)` estima el coste restante.
- `f(n)` ordena los candidatos.
- La heurística dirige la búsqueda hacia el objetivo.
- Una heurística admisible no sobreestima el coste real restante.
- Una heurística consistente cumple una desigualdad triangular.
- Con `h(n) = 0`, A\* se comporta como Dijkstra.
- El conjunto abierto contiene estados pendientes.
- El conjunto cerrado contiene estados expandidos.
- A\* utiliza una cola de prioridad.
- Las aristas se relajan igual que en Dijkstra.
- Los predecesores permiten reconstruir la ruta.
- Manhattan es adecuada para grids con cuatro movimientos.
- La distancia octil es apropiada para ocho movimientos con diagonales de coste `√2`.
- Los obstáculos se excluyen del espacio transitable.
- Los costmaps pueden representar riesgo y cercanía a obstáculos.
- A\* se utiliza en navegación y planificación robótica.
- El camino global todavía debe ser suavizado y ejecutado por un controlador.
- Una heurística más informativa puede reducir la exploración.
- Una heurística incorrecta puede perder optimalidad.

---

### 3.4.35. Conexiones y siguiente lectura recomendada

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | A\* trabaja con vértices, aristas, vecinos y pesos |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Requiere comprender grafos ponderados y dirigidos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Busca un camino de coste mínimo entre dos vértices |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Puede implementarse sobre listas de adyacencia o cuadrículas |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS encuentra caminos mínimos sin pesos |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | A\* añade una heurística a la lógica de Dijkstra |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | Permite comparar A\* con Bellman-Ford y Floyd-Warshall |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | A\* puede actuar como planificador global |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Se aplica a grids, roadmaps y espacios de configuraciones |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#61-introducción-a-slam) | El mapa estimado puede utilizarse para planificar |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | SLAM estima poses; A\* busca rutas sobre una representación navegable |

Lecturas recomendadas:

1. [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos)  
   Para estudiar problemas con pesos negativos y caminos entre todos los pares.

2. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para aplicar grids, costmaps y planificación global a robots móviles.

3. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento)  
   Para conectar A\* con roadmaps y espacios de configuraciones.

4. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#61-introducción-a-slam)  
   Para comprender de dónde puede proceder el mapa utilizado por el planificador.

> **Idea de continuidad:**  
> Dijkstra introduce la optimalidad basada en costes. A\* añade una heurística para orientar la búsqueda. Los siguientes apartados ampliarán el estudio hacia otros algoritmos y hacia su aplicación directa en navegación y planificación robótica.

<a id="3-5-otros-algoritmos-de-caminos-minimos"></a>

## 3.5. Otros algoritmos de caminos mínimos

Dijkstra y A* resuelven una parte importante de los problemas de caminos mínimos, pero no cubren todos los casos.

Existen situaciones en las que:

- aparecen aristas con peso negativo;
- se necesita detectar si existe un ciclo negativo;
- interesa conocer la distancia mínima entre todos los pares de vértices;
- se quiere trabajar directamente con una matriz de distancias;
- no existe un único origen o un único destino;
- se necesita comparar distintos modelos de planificación global.

En este apartado se estudian dos algoritmos fundamentales:

1. **Bellman-Ford**, orientado a caminos mínimos desde un único origen y capaz de trabajar con pesos negativos;
2. **Floyd-Warshall**, orientado a calcular caminos mínimos entre todos los pares de vértices mediante programación dinámica.

> **Idea principal:**  
> La elección del algoritmo depende de la estructura del problema, del tipo de pesos y del número de consultas que se quieren resolver.

---

### 3.5.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC35["3.5. Otros algoritmos de caminos mínimos"]

    SEC3 --> SEC35

    SEC35 --> BF["Bellman-Ford"]
    SEC35 --> FW["Floyd-Warshall"]
    SEC35 --> NEG["Pesos y ciclos negativos"]
    SEC35 --> DP["Programación dinámica"]
    SEC35 --> COMP["Comparación de algoritmos"]
    SEC35 --> ROB["Aplicaciones en robótica"]
    SEC35 --> CODE["Código, imágenes y vídeo"]

    BF --> RELAX["Relajación repetida"]
    FW --> MAT["Matriz de distancias"]
    NEG --> DET["Detección de ciclos negativos"]
    DP --> INT["Vértices intermedios"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC35 section;
    class BF,FW,NEG,DP,COMP,ROB,CODE,RELAX,MAT,DET,INT item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC35 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos" "Ir a 3.5. Otros algoritmos de caminos mínimos"
    click BF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#356-algoritmo-de-bellman-ford" "Ir a Bellman-Ford"
    click FW "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3516-algoritmo-de-floyd-warshall" "Ir a Floyd-Warshall"
    click NEG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3512-ciclos-negativos" "Ir a ciclos negativos"
    click DP "https://github.com/IvanCS-Chenfu/M-todos-Matem-todos/wiki/Grafos#3518-idea-de-programación-dinámica" "Ir a programación dinámica"
    click COMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3525-comparación-de-algoritmos-de-caminos-mínimos" "Ir a la comparación"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3526-aplicaciones-en-robótica" "Ir a aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3527-código-de-bellman-ford" "Ir al código"
```

---

### 3.5.2. Objetivo del apartado

El objetivo de este apartado es comprender cuándo conviene utilizar Bellman-Ford o Floyd-Warshall en lugar de Dijkstra o A*.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué ocurre cuando un grafo contiene pesos negativos?
- ¿Por qué Dijkstra no es adecuado en ese caso?
- ¿Cómo relaja Bellman-Ford todas las aristas?
- ¿Por qué se realizan hasta `|V| - 1` iteraciones?
- ¿Cómo se detecta un ciclo negativo?
- ¿Qué significa que el coste mínimo no esté bien definido?
- ¿Cómo calcula Floyd-Warshall las distancias entre todos los pares?
- ¿Qué representa el vértice intermedio `k`?
- ¿Cómo se actualiza una matriz de distancias?
- ¿Cómo se reconstruyen caminos con una matriz de siguientes o predecesores?
- ¿Qué complejidad temporal y espacial tiene cada algoritmo?
- ¿Qué algoritmo conviene utilizar en cada situación?
- ¿Cómo se aplican estos algoritmos a planificación global y robótica?

---

### 3.5.3. Clasificación general del problema

Los problemas de caminos mínimos pueden clasificarse según la consulta que se desea resolver.

| Tipo de problema | Descripción |
|---|---|
| Un origen, un destino | Camino mínimo entre dos vértices concretos |
| Un origen, todos los destinos | Distancias mínimas desde un origen |
| Todos los orígenes, todos los destinos | Distancias mínimas entre cada par |
| Pesos no negativos | Pueden utilizarse Dijkstra o A* |
| Pesos negativos sin ciclos negativos alcanzables | Puede utilizarse Bellman-Ford |
| Ciclos negativos alcanzables | Algunas distancias mínimas pueden no estar definidas |

Bellman-Ford resuelve principalmente:

```text
un origen → todos los destinos
```

Floyd-Warshall resuelve:

```text
todos los orígenes → todos los destinos
```

---

### 3.5.4. Recordatorio: coste de un camino

Sea un camino:

```text
v₀ → v₁ → v₂ → ... → vₖ
```

Su coste total es:

```text
w(v₀, v₁)
+ w(v₁, v₂)
+ ...
+ w(vₖ₋₁, vₖ)
```

Un camino mínimo es aquel cuya suma de pesos es menor que la de cualquier alternativa válida.

Cuando todos los pesos son no negativos, añadir más aristas nunca reduce el coste acumulado.

Con pesos negativos, una ruta más larga puede resultar más barata.

Ejemplo:

```text
A → B = 4
A → C = 7
C → B = -6
```

Camino directo:

```text
A → B = 4
```

Camino alternativo:

```text
A → C → B = 7 - 6 = 1
```

El camino con más aristas es el de menor coste.

---

### 3.5.5. Por qué son necesarios otros algoritmos

Dijkstra fija definitivamente la distancia del vértice pendiente con menor coste conocido.

Esta decisión es correcta cuando todos los pesos son no negativos.

Sin embargo, con una arista negativa puede aparecer posteriormente una ruta que reduzca una distancia ya considerada definitiva.

A* presenta el mismo problema si se aplica directamente con costes negativos.

Floyd-Warshall responde además a una necesidad diferente: calcular todas las distancias entre todos los pares sin ejecutar por separado una búsqueda completa para cada consulta.

Por tanto:

```text
Bellman-Ford → pesos negativos y un origen
Floyd-Warshall → todos los pares
```

---

### 3.5.6. Algoritmo de Bellman-Ford

Bellman-Ford calcula las distancias mínimas desde un origen hacia todos los vértices alcanzables.

Puede trabajar con:

- grafos dirigidos;
- grafos no dirigidos;
- pesos positivos;
- pesos iguales a cero;
- pesos negativos.

También puede detectar ciclos negativos alcanzables desde el origen.

El algoritmo no selecciona un único vértice mínimo en cada paso.

En su lugar, recorre repetidamente todas las aristas e intenta mejorar las distancias.

> **Idea principal:**  
> Bellman-Ford propaga las mejoras por el grafo mediante relajaciones sucesivas.

---

### 3.5.7. Inicialización de Bellman-Ford

Se mantienen dos estructuras principales:

```text
distancia[v]
predecesor[v]
```

Inicialmente:

```text
distancia[origen] = 0
distancia[resto] = ∞
predecesor[todos] = ninguno
```

Ejemplo:

| Vértice | Distancia inicial | Predecesor |
|---|---:|---|
| A | 0 | — |
| B | ∞ | — |
| C | ∞ | — |
| D | ∞ | — |

El origen es el único vértice alcanzable al principio.

---

### 3.5.8. Relajación de una arista

Para una arista dirigida:

```text
u → v
```

con peso:

```text
w(u, v)
```

se calcula:

```text
candidato = distancia[u] + w(u, v)
```

Si:

```text
candidato < distancia[v]
```

se actualiza:

```text
distancia[v] = candidato
predecesor[v] = u
```

Esta operación es la misma idea de relajación utilizada por Dijkstra y A*.

La diferencia está en el orden y en el número de veces que se examinan las aristas.

---

### 3.5.9. Por qué se repiten todas las aristas

Una mejora puede necesitar varias iteraciones para propagarse.

Supongamos:

```text
A → B → C → D
```

Si las aristas se recorren en un orden poco favorable, la mejora puede avanzar únicamente una posición durante cada pasada.

En el peor caso, un camino simple puede contener:

```text
|V| - 1
```

aristas.

Por eso Bellman-Ford realiza como máximo:

```text
|V| - 1
```

pasadas completas sobre las aristas.

Después de la iteración `i`, las distancias son correctas para los caminos mínimos que utilizan como máximo `i` aristas.

---

### 3.5.10. Pseudocódigo de Bellman-Ford

```text
BELLMAN_FORD(grafo, origen):

    para cada vértice v:
        distancia[v] = infinito
        predecesor[v] = ninguno

    distancia[origen] = 0

    repetir |V| - 1 veces:

        hubo_cambio = falso

        para cada arista (u, v, peso):

            si distancia[u] no es infinito
               y distancia[u] + peso < distancia[v]:

                distancia[v] = distancia[u] + peso
                predecesor[v] = u
                hubo_cambio = verdadero

        si no hubo_cambio:
            terminar anticipadamente

    para cada arista (u, v, peso):

        si distancia[u] + peso < distancia[v]:
            existe un ciclo negativo alcanzable

    devolver distancias y predecesores
```

La terminación anticipada evita iteraciones innecesarias cuando una pasada completa no produce ninguna mejora.

---

### 3.5.11. Ejemplo paso a paso de Bellman-Ford

Consideremos el grafo dirigido:

```text
A → B = 4
A → C = 5
B → C = -2
B → D = 6
C → D = 3
D → B = 1
```

Origen:

```text
A
```

#### Estado inicial

```text
A = 0
B = ∞
C = ∞
D = ∞
```

#### Primera pasada

Relajar `A → B`:

```text
0 + 4 < ∞
B = 4
```

Relajar `A → C`:

```text
0 + 5 < ∞
C = 5
```

Relajar `B → C`:

```text
4 - 2 = 2 < 5
C = 2
```

Relajar `B → D`:

```text
4 + 6 = 10
D = 10
```

Relajar `C → D`:

```text
2 + 3 = 5 < 10
D = 5
```

Resultado:

```text
A = 0
B = 4
C = 2
D = 5
```

Una nueva pasada puede comprobar que ya no existe ninguna mejora.

---

### 3.5.12. Ciclos negativos

Un ciclo negativo es un ciclo cuyo coste total es menor que cero.

Ejemplo:

```text
B → C = 2
C → D = -5
D → B = 1
```

Coste del ciclo:

```text
2 - 5 + 1 = -2
```

Cada vez que se recorre el ciclo, el coste disminuye en `2`.

Por tanto, no existe una distancia mínima finita hacia los vértices afectados:

```text
coste
coste - 2
coste - 4
coste - 6
...
```

El valor puede reducirse indefinidamente.

---

### 3.5.13. Detección de ciclos negativos

Después de realizar `|V| - 1` pasadas, Bellman-Ford recorre una vez más todas las aristas.

Si todavía puede relajarse alguna arista:

```text
distancia[u] + peso(u, v) < distancia[v]
```

existe un ciclo negativo alcanzable desde el origen.

Es importante distinguir:

- un ciclo negativo presente en cualquier parte del grafo;
- un ciclo negativo alcanzable desde el origen.

Si el ciclo se encuentra en una componente no alcanzable, no afecta a las distancias calculadas desde ese origen.

---

### 3.5.14. Reconstrucción de caminos en Bellman-Ford

Los predecesores se actualizan cada vez que mejora una distancia.

Ejemplo:

```text
predecesor[B] = A
predecesor[C] = B
predecesor[D] = C
```

Para reconstruir el camino hacia `D`:

```text
D ← C ← B ← A
```

Después se invierte:

```text
A → B → C → D
```

Si un vértice conserva distancia infinita, no es alcanzable desde el origen.

Si está afectado por un ciclo negativo alcanzable, no debe interpretarse su predecesor como un camino mínimo finito.

---

### 3.5.15. Complejidad de Bellman-Ford

Bellman-Ford realiza como máximo:

```text
|V| - 1
```

pasadas sobre todas las aristas.

Complejidad temporal:

```text
O(V · E)
```

Memoria:

```text
O(V)
```

sin contar la representación del grafo.

Comparado con Dijkstra, suele ser más lento.

Su ventaja es que admite pesos negativos y detecta ciclos negativos alcanzables.

---

### 3.5.16. Algoritmo de Floyd-Warshall

Floyd-Warshall calcula las distancias mínimas entre todos los pares de vértices.

El resultado es una matriz:

```text
distancia[i][j]
```

que contiene el coste mínimo desde `i` hasta `j`.

Puede trabajar con pesos negativos, siempre que no existan ciclos negativos que afecten a las rutas consideradas.

> **Idea principal:**  
> Floyd-Warshall mejora progresivamente una matriz permitiendo nuevos vértices intermedios.

---

### 3.5.17. Matriz inicial de distancias

Para un grafo con vértices:

```text
A, B, C, D
```

se crea una matriz.

Reglas iniciales:

```text
distancia[i][i] = 0
distancia[i][j] = peso(i, j) si existe arista
distancia[i][j] = ∞ si no existe conexión directa
```

Ejemplo:

| Desde / hasta | A | B | C | D |
|---|---:|---:|---:|---:|
| A | 0 | 3 | ∞ | 7 |
| B | 8 | 0 | 2 | ∞ |
| C | 5 | ∞ | 0 | 1 |
| D | 2 | ∞ | ∞ | 0 |

Esta matriz representa únicamente caminos directos y caminos vacíos desde un vértice hacia sí mismo.

---

### 3.5.18. Idea de programación dinámica

Floyd-Warshall considera progresivamente qué vértices pueden utilizarse como intermediarios.

Para cada vértice `k`, se pregunta:

```text
¿Es mejor ir de i a j directamente,
o pasar por k?
```

La actualización es:

```text
distancia[i][j] =
    min(
        distancia[i][j],
        distancia[i][k] + distancia[k][j]
    )
```

La primera opción conserva el mejor camino conocido.

La segunda construye una alternativa que pasa por `k`.

---

### 3.5.19. Significado del índice `k`

Supongamos que los vértices se ordenan:

```text
A, B, C, D
```

Después de procesar `k = B`, la matriz contiene las mejores distancias utilizando únicamente `A` y `B` como posibles intermediarios, según la formulación elegida.

Al avanzar:

```text
k = A
k = B
k = C
k = D
```

se permiten cada vez más vértices intermedios.

Al terminar, cualquier vértice puede formar parte del camino.

---

### 3.5.20. Pseudocódigo de Floyd-Warshall

```text
FLOYD_WARSHALL(matriz):

    distancia = copia de matriz

    para cada vértice k:
        para cada vértice i:
            para cada vértice j:

                alternativa =
                    distancia[i][k]
                    + distancia[k][j]

                si alternativa < distancia[i][j]:
                    distancia[i][j] = alternativa

    devolver distancia
```

Para reconstruir caminos, se mantiene además una matriz de siguientes o predecesores.

---

### 3.5.21. Ejemplo de actualización matricial

Supongamos:

```text
distancia[A][C] = ∞
distancia[A][B] = 3
distancia[B][C] = 2
```

Al permitir `B` como intermediario:

```text
distancia[A][B] + distancia[B][C]
= 3 + 2
= 5
```

Como:

```text
5 < ∞
```

se actualiza:

```text
distancia[A][C] = 5
```

La matriz registra ahora una ruta:

```text
A → B → C
```

aunque no exista una arista directa entre `A` y `C`.

---

### 3.5.22. Reconstrucción de caminos en Floyd-Warshall

La matriz de distancias solo indica el coste.

Para recuperar la secuencia de vértices puede almacenarse una matriz:

```text
siguiente[i][j]
```

Inicialmente:

```text
siguiente[i][j] = j
```

si existe una arista directa.

Cuando mejora una ruta pasando por `k`:

```text
siguiente[i][j] = siguiente[i][k]
```

Para reconstruir el camino:

```text
actual = origen

mientras actual != destino:
    actual = siguiente[actual][destino]
```

Así se obtiene la secuencia completa de vértices.

---

### 3.5.23. Detección de ciclos negativos con Floyd-Warshall

En ausencia de ciclos negativos:

```text
distancia[i][i] = 0
```

para todos los vértices.

Después del algoritmo, si aparece:

```text
distancia[i][i] < 0
```

existe un ciclo negativo alcanzable desde `i` y capaz de regresar a `i`.

Esto ocurre porque el algoritmo encuentra una ruta desde `i` hasta sí mismo con coste negativo.

Una matriz con diagonal negativa indica que algunas distancias mínimas no están bien definidas.

---

### 3.5.24. Complejidad de Floyd-Warshall

Floyd-Warshall utiliza tres bucles anidados sobre los vértices.

Complejidad temporal:

```text
O(V³)
```

Memoria:

```text
O(V²)
```

Ventajas:

- implementación compacta;
- calcula todos los pares;
- trabaja directamente con matrices;
- admite pesos negativos sin ciclos negativos problemáticos;
- permite responder rápidamente a muchas consultas posteriores.

Desventajas:

- consume mucha memoria en grafos grandes;
- procesa todos los pares aunque solo interese uno;
- puede resultar poco adecuado para grafos dispersos de gran tamaño.

---

### 3.5.25. Comparación de algoritmos de caminos mínimos

| Algoritmo | Consulta principal | Pesos negativos | Detecta ciclos negativos | Usa heurística | Complejidad típica |
|---|---|---|---|---|---|
| BFS | Un origen | No ponderado | No | No | `O(V + E)` |
| Dijkstra | Un origen | No | No | No | `O((V + E) log V)` |
| A* | Origen y objetivo | No en la implementación habitual | No | Sí | Depende de la heurística |
| Bellman-Ford | Un origen | Sí | Sí | No | `O(VE)` |
| Floyd-Warshall | Todos los pares | Sí | Sí mediante la diagonal | No | `O(V³)` |

#### Cuándo utilizar cada uno

```text
Grafo no ponderado
→ BFS

Pesos no negativos y un origen
→ Dijkstra

Pesos no negativos, un objetivo y heurística
→ A*

Pesos negativos y un origen
→ Bellman-Ford

Todos los pares y grafo pequeño o mediano
→ Floyd-Warshall
```

---

### 3.5.26. Aplicaciones en robótica

Bellman-Ford y Floyd-Warshall son menos frecuentes que Dijkstra o A* en planificación local de robots móviles, pero siguen teniendo aplicaciones importantes.

#### Bellman-Ford

Puede utilizarse cuando los pesos representan:

- recompensas transformadas en costes;
- correcciones negativas;
- diferencias de potencial;
- relaciones temporales;
- restricciones con incrementos y decrementos;
- grafos de planificación con acciones que compensan costes previos.

También es útil como herramienta de diagnóstico para detectar modelos inconsistentes representados mediante ciclos negativos.

#### Floyd-Warshall

Puede utilizarse en:

- mapas topológicos pequeños;
- tablas de distancias entre todas las habitaciones;
- planificación entre múltiples estaciones;
- robots que realizan muchas consultas sobre el mismo mapa;
- coordinación de flotas;
- asignación de tareas;
- selección de puntos de recarga;
- cálculo previo de costes entre puntos de interés.

Ejemplo:

```text
Mapa topológico fijo
    ↓
Floyd-Warshall calcula todas las distancias
    ↓
El robot consulta rápidamente cualquier par
```

---

### 3.5.27. Código de Bellman-Ford

El código completo del ejemplo se encuentra en:

- [Ver `05_1_bellman_ford.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/05_1_bellman_ford.py)

El script está guardado en:

```text
Grafos/03_algoritmos/05_1_bellman_ford.py
```

Este archivo se encarga de:

1. crear un grafo dirigido ponderado;
2. incluir pesos positivos y negativos;
3. conservar un orden explícito de relajación;
4. inicializar distancias y predecesores;
5. recorrer todas las aristas durante varias pasadas;
6. registrar cada relajación;
7. terminar anticipadamente cuando una pasada no produce mejoras;
8. realizar una pasada adicional para detectar ciclos negativos;
9. reconstruir el camino mínimo;
10. comparar el resultado con NetworkX.

En este apartado solo se muestra el código que crea el grafo y calcula Bellman-Ford. No se hace referencia al código encargado de dibujar o animar los estados.

#### Definición de las aristas

La función `obtener_aristas_bellman_ford()` devuelve las aristas en el mismo orden en el que serán relajadas:

```python
def obtener_aristas_bellman_ford():
    """
    Devuelve las aristas en el orden usado por Bellman-Ford.

    El orden es deliberadamente poco favorable: las aristas cercanas al
    destino aparecen antes que las cercanas al origen. Esto obliga a que
    las mejoras se propaguen durante varias pasadas y permite observar
    claramente la diferencia con Dijkstra y A*.
    """

    return [
        ("G", "I", 4),
        ("H", "I", 2),
        ("G", "H", -1),

        ("F", "H", 4),
        ("F", "G", 2),

        ("E", "G", 5),
        ("E", "F", -1),

        ("D", "F", 3),

        ("C", "E", 5),

        ("B", "F", 7),
        ("B", "E", 4),

        ("C", "B", -2),

        ("A", "D", 5),
        ("A", "C", 4),
        ("A", "B", 6),
    ]
```

Cada elemento tiene la forma:

```text
(origen, destino, peso)
```

El orden se ha elegido deliberadamente para que las aristas próximas al destino se examinen antes que las próximas al origen.

Esto obliga a que las mejoras se propaguen a través de varias pasadas y permite observar con claridad el comportamiento característico de Bellman-Ford.

El grafo contiene tres pesos negativos:

```text
G → H = -1
E → F = -1
C → B = -2
```

Estos pesos no forman un ciclo negativo en la ejecución predeterminada.

#### Creación del grafo

La función `crear_grafo_bellman_ford()` crea un grafo dirigido mediante `nx.DiGraph`:

```python
def crear_grafo_bellman_ford(
    incluir_ciclo_negativo=False,
):
    """
    Crea un grafo dirigido ponderado para estudiar Bellman-Ford.

    El caso predeterminado contiene pesos negativos, pero no un ciclo
    negativo. Si ``incluir_ciclo_negativo`` es verdadero, se añade la
    arista I→C con peso -5. Esa arista forma un ciclo negativo alcanzable
    desde A y permite probar la detección del algoritmo.
    """

    grafo = nx.DiGraph()

    aristas = obtener_aristas_bellman_ford()

    if incluir_ciclo_negativo:
        aristas = list(aristas) + [
            ("I", "C", -5),
        ]

    grafo.add_weighted_edges_from(aristas)

    # Se conserva el orden explícito porque Bellman-Ford depende de él
    # para la evolución intermedia, aunque no para el resultado final.
    grafo.graph["relaxation_edges"] = list(aristas)

    return grafo
```

La ejecución normal utiliza:

```python
incluir_ciclo_negativo = False
```

También existe un modo opcional:

```python
incluir_ciclo_negativo = True
```

que añade:

```text
I → C = -5
```

Esta arista crea un ciclo negativo alcanzable desde `A` y permite comprobar que el algoritmo lo detecta.

El orden de las aristas se guarda en:

```python
grafo.graph["relaxation_edges"]
```

Aunque el orden no modifica el resultado final cuando no existen ciclos negativos, sí modifica la evolución intermedia y el número de pasadas necesarias para propagar las mejoras.

#### Recuperación del orden de relajación

La función `obtener_orden_relajacion()` recupera el orden almacenado en el grafo:

```python
def obtener_orden_relajacion(grafo):
    """
    Recupera el orden explícito de relajación del grafo.
    """

    aristas = grafo.graph.get("relaxation_edges")

    if aristas is None:
        return [
            (
                origen,
                destino,
                datos.get("weight", 1),
            )
            for origen, destino, datos
            in grafo.edges(data=True)
        ]

    return list(aristas)
```

Si el grafo no contiene la lista explícita, la función genera una lista a partir de las aristas existentes.

#### Validación del origen y el destino

Antes de ejecutar el algoritmo se comprueba que ambos vértices pertenezcan al grafo:

```python
def validar_origen_y_destino(
    grafo,
    origen,
    destino,
):
    """
    Comprueba que origen y destino existan en el grafo.
    """

    if origen not in grafo:
        raise ValueError(
            f"El origen {origen!r} no existe en el grafo."
        )

    if destino not in grafo:
        raise ValueError(
            f"El destino {destino!r} no existe en el grafo."
        )
```

Esta validación evita iniciar el cálculo con identificadores inexistentes.

#### Registro de estados

La función `crear_estado_bellman_ford()` crea una copia independiente de cada estado:

```python
def crear_estado_bellman_ford(
    distances,
    predecessors,
    edge_order,
    message,
    iteration,
    max_iterations,
    pass_changes,
    processed_edges,
    phase,
    active_edge=None,
    active_edge_index=None,
    current_source=None,
    current_target=None,
    action=None,
    candidate=None,
    old_distance=None,
    edge_weight=None,
    final_path=None,
    final_distances=False,
    negative_cycle=False,
):
    """
    Crea una copia independiente del estado actual de Bellman-Ford.
    """

    return {
        "distances": dict(distances),
        "predecessors": dict(predecessors),
        "edge_order": list(edge_order),
        "active_edge": active_edge,
        "active_edge_index": active_edge_index,
        "current_source": current_source,
        "current_target": current_target,
        "action": action,
        "candidate": candidate,
        "old_distance": old_distance,
        "edge_weight": edge_weight,
        "final_path": list(final_path or []),
        "iteration": iteration,
        "max_iterations": max_iterations,
        "pass_changes": pass_changes,
        "processed_edges": processed_edges,
        "phase": phase,
        "final_distances": final_distances,
        "negative_cycle": negative_cycle,
        "message": message,
    }
```

Cada estado almacena:

| Campo | Información |
|---|---|
| `distances` | Mejor distancia conocida hacia cada vértice |
| `predecessors` | Predecesor actual de cada vértice |
| `edge_order` | Orden completo de relajación |
| `active_edge` | Arista examinada |
| `active_edge_index` | Posición de la arista en la pasada |
| `current_source` | Origen de la arista actual |
| `current_target` | Destino de la arista actual |
| `action` | Resultado de la operación |
| `candidate` | Distancia candidata |
| `old_distance` | Distancia anterior |
| `edge_weight` | Peso de la arista |
| `iteration` | Número de pasada |
| `pass_changes` | Mejoras acumuladas en la pasada |
| `processed_edges` | Aristas ya examinadas |
| `phase` | Fase del algoritmo |
| `negative_cycle` | Indica si se detectó un ciclo negativo |
| `final_path` | Camino mínimo reconstruido |
| `message` | Explicación del paso |

Las copias son necesarias porque las distancias y los predecesores continúan cambiando durante las siguientes relajaciones.

#### Reconstrucción del camino

La función `reconstruir_camino()` sigue la cadena de predecesores desde el destino hasta el origen:

```python
def reconstruir_camino(
    predecesores,
    origen,
    destino,
):
    """
    Reconstruye un camino siguiendo los predecesores hacia atrás.

    El conjunto ``visitados`` evita un bucle infinito si se llama por
    error después de detectar un ciclo en la cadena de predecesores.
    """

    if origen == destino:
        return [origen]

    if predecesores.get(destino) is None:
        return []

    camino_inverso = []
    visitados = set()
    actual = destino

    while actual is not None:
        if actual in visitados:
            return []

        visitados.add(actual)
        camino_inverso.append(actual)

        if actual == origen:
            break

        actual = predecesores.get(actual)

    if not camino_inverso or camino_inverso[-1] != origen:
        return []

    return list(reversed(camino_inverso))
```

Para el ejemplo, la cadena inversa es:

```text
I ← H ← G ← F ← E ← B ← C ← A
```

Al invertirla se obtiene:

```text
A → C → B → E → F → G → H → I
```

El conjunto `visitados` evita un bucle infinito si la cadena de predecesores contiene accidentalmente un ciclo.

#### Ejecución de Bellman-Ford paso a paso

La función principal es `ejecutar_bellman_ford_por_pasos()`:

```python
def ejecutar_bellman_ford_por_pasos(
    grafo,
    origen,
    destino,
):
    """
    Ejecuta Bellman-Ford y registra todas las relajaciones.

    Se realizan como máximo |V|-1 pasadas. Si una pasada completa no
    produce cambios, el algoritmo termina anticipadamente. Después se
    examinan nuevamente las aristas para detectar un ciclo negativo
    alcanzable desde el origen.
    """

    validar_origen_y_destino(
        grafo=grafo,
        origen=origen,
        destino=destino,
    )

    edge_order = obtener_orden_relajacion(grafo)
    max_iterations = grafo.number_of_nodes() - 1

    distances = {
        node: float("inf")
        for node in grafo.nodes()
    }

    predecessors = {
        node: None
        for node in grafo.nodes()
    }

    distances[origen] = 0

    states = []
    passes_completed = 0
    early_stop = False

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=(
                f"Inicialización: d({origen}) = 0 y el resto "
                "de distancias se establece a infinito."
            ),
            iteration=0,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=0,
            phase="initial",
        )
    )

    for iteration in range(1, max_iterations + 1):
        pass_changes = 0

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=(
                    f"Comienza la pasada {iteration}. "
                    "Todas las aristas se examinarán en orden."
                ),
                iteration=iteration,
                max_iterations=max_iterations,
                pass_changes=pass_changes,
                processed_edges=0,
                phase="relaxation",
            )
        )

        for edge_index, (origin, target, weight) in enumerate(edge_order):
            old_distance = distances[target]

            if distances[origin] == float("inf"):
                candidate = float("inf")
                action = "unreachable_source"
                message = (
                    f"No se relaja {origin}→{target}: "
                    f"{origin} todavía no es alcanzable."
                )
            else:
                candidate = distances[origin] + weight

                if candidate < old_distance:
                    distances[target] = candidate
                    predecessors[target] = origin
                    pass_changes += 1
                    action = "improvement"
                    message = (
                        f"Mejora para {target}: su distancia pasa de "
                        f"{old_distance} a {candidate} y su "
                        f"predecesor pasa a ser {origin}."
                    )
                else:
                    action = "no_improvement"
                    message = (
                        f"La arista {origin}→{target} propone "
                        f"{candidate}; no mejora la distancia actual "
                        f"de {target} ({old_distance})."
                    )

            states.append(
                crear_estado_bellman_ford(
                    distances=distances,
                    predecessors=predecessors,
                    edge_order=edge_order,
                    message=message,
                    iteration=iteration,
                    max_iterations=max_iterations,
                    pass_changes=pass_changes,
                    processed_edges=edge_index + 1,
                    phase="relaxation",
                    active_edge=(origin, target),
                    active_edge_index=edge_index,
                    current_source=origin,
                    current_target=target,
                    action=action,
                    candidate=candidate,
                    old_distance=old_distance,
                    edge_weight=weight,
                )
            )

        passes_completed = iteration

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=(
                    f"Finaliza la pasada {iteration} con "
                    f"{pass_changes} mejora(s)."
                ),
                iteration=iteration,
                max_iterations=max_iterations,
                pass_changes=pass_changes,
                processed_edges=len(edge_order),
                phase="relaxation",
            )
        )

        if pass_changes == 0:
            early_stop = True

            states.append(
                crear_estado_bellman_ford(
                    distances=distances,
                    predecessors=predecessors,
                    edge_order=edge_order,
                    message=(
                        "No se produjo ninguna mejora. Las distancias "
                        "han convergido y no son necesarias más pasadas."
                    ),
                    iteration=iteration,
                    max_iterations=max_iterations,
                    pass_changes=0,
                    processed_edges=len(edge_order),
                    phase="converged",
                )
            )
            break

    # Pasada adicional: no actualiza distancias, solo comprueba si alguna
    # arista todavía podría mejorar.
    negative_cycle = False
    negative_cycle_edge = None

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=(
                "Comienza la pasada adicional para comprobar si existe "
                "un ciclo negativo alcanzable desde el origen."
            ),
            iteration=passes_completed,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=0,
            phase="negative_cycle_check",
        )
    )

    for edge_index, (origin, target, weight) in enumerate(edge_order):
        old_distance = distances[target]

        if distances[origin] == float("inf"):
            candidate = float("inf")
            action = "unreachable_source"
            message = (
                f"{origin} no es alcanzable; la arista "
                f"{origin}→{target} no puede revelar una mejora."
            )
        else:
            candidate = distances[origin] + weight

            if candidate < old_distance:
                negative_cycle = True
                negative_cycle_edge = (origin, target)
                action = "negative_cycle"
                message = (
                    f"La arista {origin}→{target} todavía podría reducir "
                    f"d({target}) de {old_distance} a {candidate}. "
                    "Existe un ciclo negativo alcanzable."
                )
            else:
                action = "no_improvement"
                message = (
                    f"{origin}→{target} no produce una mejora adicional."
                )

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=message,
                iteration=passes_completed,
                max_iterations=max_iterations,
                pass_changes=0,
                processed_edges=edge_index + 1,
                phase="negative_cycle_check",
                active_edge=(origin, target),
                active_edge_index=edge_index,
                current_source=origin,
                current_target=target,
                action=action,
                candidate=candidate,
                old_distance=old_distance,
                edge_weight=weight,
                negative_cycle=negative_cycle,
            )
        )

        if negative_cycle:
            break

    if negative_cycle:
        path = []
        path_cost = None
        final_message = (
            "Bellman-Ford ha detectado un ciclo negativo alcanzable. "
            "Las distancias afectadas no tienen un mínimo finito."
        )
    else:
        path = reconstruir_camino(
            predecesores=predecessors,
            origen=origen,
            destino=destino,
        )
        path_cost = distances[destino]
        final_message = (
            "Bellman-Ford ha terminado sin detectar ciclos negativos. "
            f"Se resalta el camino mínimo desde {origen} hasta {destino}."
        )

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=final_message,
            iteration=passes_completed,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=len(edge_order),
            phase="finished",
            final_path=path,
            final_distances=not negative_cycle,
            negative_cycle=negative_cycle,
            active_edge=negative_cycle_edge,
            current_source=(
                negative_cycle_edge[0]
                if negative_cycle_edge
                else None
            ),
            current_target=(
                negative_cycle_edge[1]
                if negative_cycle_edge
                else None
            ),
        )
    )

    return {
        "states": states,
        "distances": distances,
        "predecessors": predecessors,
        "passes_completed": passes_completed,
        "early_stop": early_stop,
        "negative_cycle": negative_cycle,
        "negative_cycle_edge": negative_cycle_edge,
        "path": path,
        "path_cost": path_cost,
    }
```

La inicialización establece:

```python
distances[origen] = 0
```

y asigna infinito al resto de vértices:

```text
d(A) = 0
d(resto) = ∞
```

El número máximo de pasadas es:

```python
max_iterations = grafo.number_of_nodes() - 1
```

En cada pasada se examinan todas las aristas.

Para una arista:

```text
origen → destino
```

se calcula:

```python
candidate = distances[origin] + weight
```

Si:

```python
candidate < old_distance
```

se actualizan:

```python
distances[target] = candidate
predecessors[target] = origin
```

Cuando una pasada completa no produce ninguna mejora:

```python
if pass_changes == 0:
```

el algoritmo termina anticipadamente.

Después se realiza una pasada adicional sin modificar las distancias. Si alguna arista todavía puede mejorar un valor:

```python
candidate < old_distance
```

se detecta un ciclo negativo alcanzable.

#### Comprobación con NetworkX

La implementación manual se compara con `nx.single_source_bellman_ford`:

```python
def comprobar_con_networkx(
    grafo,
    origen,
    destino,
    resultado,
):
    """
    Compara la implementación manual con NetworkX.
    """

    try:
        distances_networkx, paths_networkx = (
            nx.single_source_bellman_ford(
                grafo,
                source=origen,
                weight="weight",
            )
        )

        networkx_negative_cycle = False
        networkx_path = paths_networkx.get(destino, [])
        networkx_cost = distances_networkx.get(
            destino,
            float("inf"),
        )

    except nx.NetworkXUnbounded:
        networkx_negative_cycle = True
        networkx_path = []
        networkx_cost = None
        distances_networkx = {}

    if resultado["negative_cycle"]:
        distances_match = networkx_negative_cycle
        path_match = networkx_negative_cycle
        cost_match = networkx_negative_cycle
    else:
        distances_match = all(
            resultado["distances"][node]
            == distances_networkx.get(node, float("inf"))
            for node in grafo.nodes()
        )
        path_match = resultado["path"] == networkx_path
        cost_match = resultado["path_cost"] == networkx_cost

    return {
        "negative_cycle_match": (
            resultado["negative_cycle"]
            == networkx_negative_cycle
        ),
        "distances_match": distances_match,
        "path_match": path_match,
        "cost_match": cost_match,
        "networkx_path": networkx_path,
        "networkx_cost": networkx_cost,
    }
```

La comprobación verifica:

- la detección de ciclos negativos;
- todas las distancias;
- el camino hacia el destino;
- el coste total.

#### Resultado calculado

Para:

```text
origen = A
destino = I
```

las distancias finales son:

| Vértice | Distancia | Predecesor |
|---|---:|---|
| A | 0 | — |
| B | 2 | C |
| C | 4 | A |
| D | 5 | A |
| E | 6 | B |
| F | 5 | E |
| G | 7 | F |
| H | 6 | G |
| I | 8 | H |

El camino mínimo es:

```text
A → C → B → E → F → G → H → I
```

Su coste es:

```text
4 - 2 + 4 - 1 + 2 - 1 + 2 = 8
```

Debido al orden de relajación elegido, el ejemplo completa ocho pasadas. La última no produce cambios y activa la terminación anticipada.

> **Idea clave:**  
> Bellman-Ford no convierte vértices en definitivos uno por uno. Recorre repetidamente todas las aristas hasta que las mejoras dejan de propagarse.

---

### 3.5.28. Resultado visual de Bellman-Ford

La imagen final generada por el script se encuentra en:

- [Ver `05_1_bellman_ford.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/05_1_bellman_ford.png)

![Estado final de Bellman-Ford](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/05_1_bellman_ford.png)

La imagen muestra un grafo dirigido, por lo que cada arista incluye una flecha.

Los pesos negativos se distinguen del resto y permiten comprobar que Bellman-Ford puede trabajar con ellos siempre que no exista un ciclo negativo alcanzable.

A la izquierda aparecen las tarjetas con:

```text
vértice
distancia
predecesor
```

En el estado final, las distancias alcanzables aparecen como resultados finales.

Las aristas verdes forman el árbol de predecesores y el camino seleccionado entre `A` e `I` aparece resaltado en rojo:

```text
A → C → B → E → F → G → H → I
```

Debajo del grafo aparece el orden completo de aristas utilizado durante cada pasada.

En el estado final, el panel informa de que Bellman-Ford ha terminado sin detectar un ciclo negativo alcanzable.

> **Interpretación:**  
> La visualización permite observar que los pesos negativos reducen algunas distancias, pero no provocan un descenso indefinido porque el grafo predeterminado no contiene ciclos negativos.

---

### 3.5.29. Vídeo o demostración visual de Bellman-Ford

[05_1_bellman_ford.webm](https://github.com/user-attachments/assets/65eb2d37-cacb-4ad0-a683-37dd99908461)

El vídeo muestra la ejecución completa del algoritmo, desde la inicialización hasta la comprobación final de ciclos negativos.

Durante la animación se observa:

1. la asignación de distancia `0` a `A`;
2. la asignación de infinito al resto de vértices;
3. el comienzo de cada pasada;
4. el recorrido ordenado de todas las aristas;
5. las aristas cuyo origen todavía no es alcanzable;
6. el cálculo de cada distancia candidata;
7. la actualización de distancias;
8. el cambio de predecesores;
9. las aristas que no producen mejoras;
10. la propagación gradual de los costes;
11. el final de cada pasada;
12. la pasada sin cambios;
13. la terminación anticipada;
14. la pasada adicional de comprobación;
15. la confirmación de que no existe un ciclo negativo;
16. el resaltado del camino mínimo.

El panel inferior permite seguir el orden de procesamiento:

```text
Amarillo → arista pendiente
Azul     → arista ya examinada
Rojo     → arista actual
Morado   → comprobación de ciclos negativos
```

Las tarjetas de la izquierda evolucionan desde:

```text
d = ∞
pred = —
```

hasta sus valores finales.

La animación muestra una diferencia importante respecto a Dijkstra y A*:

```text
Dijkstra y A* seleccionan candidatos mediante una cola de prioridad.
Bellman-Ford vuelve a recorrer todas las aristas durante varias pasadas.
```

Al terminar:

- todas las distancias alcanzables han convergido;
- los predecesores forman un árbol de caminos mínimos;
- no se detecta un ciclo negativo;
- el camino `A → I` tiene coste `8`.

> **Idea visual principal:**  
> Cada pasada permite que las mejoras avancen un poco más por el grafo hasta que una vuelta completa deja de modificar las distancias.

---

### 3.5.30. Código de Floyd-Warshall

El código completo del ejemplo se encuentra en:

- [Ver `05_2_floyd_warshall.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/05_2_floyd_warshall.py)

El script está guardado en:

```text
Grafos/03_algoritmos/05_2_floyd_warshall.py
```

Este archivo se encarga de:

1. crear el mismo grafo dirigido utilizado con Bellman-Ford;
2. construir la matriz inicial de distancias;
3. construir la matriz de siguientes;
4. habilitar progresivamente cada vértice como intermedio;
5. actualizar todas las distancias entre todos los pares;
6. registrar las mejoras;
7. reconstruir caminos mediante la matriz de siguientes;
8. detectar ciclos negativos mediante la diagonal;
9. comparar la matriz completa con NetworkX.

En este apartado solo se muestra el script que crea el grafo y ejecuta Floyd-Warshall. No se hace referencia al código encargado de representar la animación.

#### Definición de las aristas

Floyd-Warshall utiliza el mismo grafo dirigido que Bellman-Ford:

```python
def obtener_aristas_floyd_warshall():
    """
    Devuelve el mismo grafo dirigido utilizado con Bellman-Ford.

    Mantener los mismos pesos, incluidos los negativos, permite comparar:
    - Bellman-Ford: un origen hacia todos los destinos;
    - Floyd-Warshall: todos los orígenes hacia todos los destinos.
    """

    return [
        ("G", "I", 4),
        ("H", "I", 2),
        ("G", "H", -1),

        ("F", "H", 4),
        ("F", "G", 2),

        ("E", "G", 5),
        ("E", "F", -1),

        ("D", "F", 3),

        ("C", "E", 5),

        ("B", "F", 7),
        ("B", "E", 4),

        ("C", "B", -2),

        ("A", "D", 5),
        ("A", "C", 4),
        ("A", "B", 6),
    ]
```

Esto permite comparar directamente:

```text
Bellman-Ford  → un origen hacia todos los destinos
Floyd-Warshall → todos los orígenes hacia todos los destinos
```

#### Creación del grafo

La función `crear_grafo_floyd_warshall()` construye el grafo y contiene el mismo modo opcional para introducir un ciclo negativo:

```python
def crear_grafo_floyd_warshall(
    incluir_ciclo_negativo=False,
):
    """
    Crea el grafo dirigido ponderado del apartado.

    Por defecto contiene pesos negativos, pero no ciclos negativos.

    El modo opcional añade I→C con peso -5. Esa arista permite comprobar
    cómo Floyd-Warshall detecta un ciclo negativo mediante una entrada
    negativa en la diagonal de la matriz.
    """

    grafo = nx.DiGraph()

    aristas = obtener_aristas_floyd_warshall()

    if incluir_ciclo_negativo:
        aristas = list(aristas) + [
            ("I", "C", -5),
        ]

    grafo.add_weighted_edges_from(aristas)

    return grafo
```

En el modo normal:

```python
incluir_ciclo_negativo = False
```

El grafo contiene pesos negativos, pero ninguna entrada de la diagonal termina siendo negativa.

#### Construcción de las matrices iniciales

La función `crear_matrices_iniciales()` crea:

```text
distances[i][j]
next_nodes[i][j]
```

```python
def crear_matrices_iniciales(grafo):
    """
    Construye las matrices iniciales de distancia y siguiente vértice.

    Reglas:
    - d(i, i) = 0;
    - d(i, j) = peso de la arista directa;
    - d(i, j) = infinito si no hay conexión directa;
    - siguiente(i, j) = j cuando existe una arista directa.
    """

    nodes = sorted(grafo.nodes())

    distances = {
        origin: {
            destination: float("inf")
            for destination in nodes
        }
        for origin in nodes
    }

    next_nodes = {
        origin: {
            destination: None
            for destination in nodes
        }
        for origin in nodes
    }

    for node in nodes:
        distances[node][node] = 0
        next_nodes[node][node] = node

    for origin, destination, data in grafo.edges(data=True):
        weight = data.get("weight", 1)

        if weight < distances[origin][destination]:
            distances[origin][destination] = weight
            next_nodes[origin][destination] = destination

    return nodes, distances, next_nodes
```

Las reglas iniciales son:

```text
d(i, i) = 0
d(i, j) = peso(i, j) si existe una arista directa
d(i, j) = ∞ si no existe conexión directa
```

La matriz `next_nodes` guarda el siguiente vértice que debe visitarse para reconstruir el camino.

#### Copia de matrices

Cada estado necesita conservar una copia independiente:

```python
def copiar_matriz(matrix):
    """
    Crea una copia independiente de una matriz basada en diccionarios.
    """

    return {
        row_name: dict(row)
        for row_name, row in matrix.items()
    }
```

Sin esta copia, las matrices almacenadas en estados anteriores cambiarían al continuar el algoritmo.

#### Reconstrucción mediante la matriz de siguientes

La función `reconstruir_camino_floyd()` utiliza:

```text
next_nodes[actual][destino]
```

para avanzar por el camino:

```python
def reconstruir_camino_floyd(
    next_nodes,
    origin,
    destination,
):
    """
    Reconstruye un camino usando la matriz de siguientes.

    Se incluye una protección contra bucles para evitar una reconstrucción
    infinita si se intenta usar la matriz después de detectar un ciclo
    negativo.
    """

    if next_nodes[origin][destination] is None:
        return []

    path = [origin]
    current = origin
    maximum_steps = len(next_nodes) + 1

    for _ in range(maximum_steps):
        if current == destination:
            return path

        current = next_nodes[current][destination]

        if current is None:
            return []

        path.append(current)

    return []
```

A diferencia de Bellman-Ford, no se retrocede mediante predecesores. Se avanza desde el origen siguiendo la siguiente decisión almacenada.

#### Unión de caminos parciales

Durante una comparación mediante `k` se reconstruyen:

```text
i → k
k → j
```

La función `unir_caminos()` los combina sin repetir el intermedio:

```python
def unir_caminos(
    first_path,
    second_path,
):
    """
    Une i→k y k→j evitando repetir el vértice intermedio.
    """

    if not first_path or not second_path:
        return []

    return first_path + second_path[1:]
```

#### Registro de estados

La función `crear_estado_floyd_warshall()` guarda las matrices y la comparación actual:

```python
def crear_estado_floyd_warshall(
    nodes,
    distances,
    next_nodes,
    message,
    phase,
    processed_intermediates,
    current_k_index,
    total_k,
    total_updates,
    updates_for_k,
    active_i=None,
    active_j=None,
    active_k=None,
    action=None,
    candidate=None,
    old_distance=None,
    distance_ik=None,
    distance_kj=None,
    candidate_path=None,
    final_path=None,
    negative_cycle_nodes=None,
):
    """
    Crea una copia independiente de un estado de Floyd-Warshall.
    """

    return {
        "nodes": list(nodes),
        "distances": copiar_matriz(distances),
        "next_nodes": copiar_matriz(next_nodes),
        "active_i": active_i,
        "active_j": active_j,
        "active_k": active_k,
        "action": action,
        "candidate": candidate,
        "old_distance": old_distance,
        "distance_ik": distance_ik,
        "distance_kj": distance_kj,
        "candidate_path": list(candidate_path or []),
        "final_path": list(final_path or []),
        "phase": phase,
        "processed_intermediates": set(processed_intermediates),
        "current_k_index": current_k_index,
        "total_k": total_k,
        "total_updates": total_updates,
        "updates_for_k": updates_for_k,
        "negative_cycle_nodes": set(negative_cycle_nodes or set()),
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `nodes` | Orden de los vértices |
| `distances` | Matriz de distancias |
| `next_nodes` | Matriz de siguientes |
| `active_i` | Origen de la celda examinada |
| `active_j` | Destino de la celda examinada |
| `active_k` | Vértice intermedio |
| `candidate` | Coste de la ruta mediante `k` |
| `old_distance` | Coste anterior |
| `distance_ik` | Distancia de `i` a `k` |
| `distance_kj` | Distancia de `k` a `j` |
| `candidate_path` | Camino candidato |
| `processed_intermediates` | Intermedios ya completados |
| `total_updates` | Mejoras acumuladas |
| `updates_for_k` | Mejoras producidas por el intermedio actual |
| `negative_cycle_nodes` | Vértices con diagonal negativa |
| `final_path` | Camino seleccionado para la comparación |

#### Ejecución de Floyd-Warshall paso a paso

La función principal es `ejecutar_floyd_warshall_por_pasos()`:

```python
def ejecutar_floyd_warshall_por_pasos(
    grafo,
    origen_comparado,
    destino_comparado,
    registrar_comparaciones_sin_mejora=False,
):
    """
    Ejecuta Floyd-Warshall y registra sus estados principales.

    La actualización central es:

        d[i][j] = min(
            d[i][j],
            d[i][k] + d[k][j]
        )

    Para mantener una animación de duración razonable, por defecto se
    registran:
    - inicio y final de cada intermedio k;
    - todas las mejoras;
    - comprobación final de la diagonal.

    Si ``registrar_comparaciones_sin_mejora`` es verdadero, también se
    guarda cada comparación válida que no produce una mejora.
    """

    if origen_comparado not in grafo:
        raise ValueError(
            f"El origen {origen_comparado!r} no existe en el grafo."
        )

    if destino_comparado not in grafo:
        raise ValueError(
            f"El destino {destino_comparado!r} no existe en el grafo."
        )

    nodes, distances, next_nodes = crear_matrices_iniciales(grafo)

    states = []
    processed_intermediates = set()
    total_updates = 0

    states.append(
        crear_estado_floyd_warshall(
            nodes=nodes,
            distances=distances,
            next_nodes=next_nodes,
            message=(
                "Matriz inicial: cero en la diagonal, pesos directos "
                "en las aristas e infinito cuando no existe conexión."
            ),
            phase="initial",
            processed_intermediates=processed_intermediates,
            current_k_index=0,
            total_k=len(nodes),
            total_updates=0,
            updates_for_k=0,
        )
    )

    for k_index, k_node in enumerate(nodes, start=1):
        updates_for_k = 0

        states.append(
            crear_estado_floyd_warshall(
                nodes=nodes,
                distances=distances,
                next_nodes=next_nodes,
                message=(
                    f"Se habilita {k_node} como posible vértice "
                    "intermedio de todos los caminos."
                ),
                phase="intermediate_start",
                processed_intermediates=processed_intermediates,
                current_k_index=k_index,
                total_k=len(nodes),
                total_updates=total_updates,
                updates_for_k=updates_for_k,
                active_k=k_node,
            )
        )

        for i_node in nodes:
            if distances[i_node][k_node] == float("inf"):
                continue

            for j_node in nodes:
                if distances[k_node][j_node] == float("inf"):
                    continue

                old_distance = distances[i_node][j_node]
                distance_ik = distances[i_node][k_node]
                distance_kj = distances[k_node][j_node]
                candidate = distance_ik + distance_kj

                path_i_k = reconstruir_camino_floyd(
                    next_nodes=next_nodes,
                    origin=i_node,
                    destination=k_node,
                )

                path_k_j = reconstruir_camino_floyd(
                    next_nodes=next_nodes,
                    origin=k_node,
                    destination=j_node,
                )

                candidate_path = unir_caminos(
                    first_path=path_i_k,
                    second_path=path_k_j,
                )

                if candidate < old_distance:
                    distances[i_node][j_node] = candidate
                    next_nodes[i_node][j_node] = (
                        next_nodes[i_node][k_node]
                    )

                    updates_for_k += 1
                    total_updates += 1

                    states.append(
                        crear_estado_floyd_warshall(
                            nodes=nodes,
                            distances=distances,
                            next_nodes=next_nodes,
                            message=(
                                f"Mejora para {i_node}→{j_node}: "
                                f"pasar por {k_node} reduce el coste de "
                                f"{old_distance} a {candidate}."
                            ),
                            phase="iteration",
                            processed_intermediates=processed_intermediates,
                            current_k_index=k_index,
                            total_k=len(nodes),
                            total_updates=total_updates,
                            updates_for_k=updates_for_k,
                            active_i=i_node,
                            active_j=j_node,
                            active_k=k_node,
                            action="improvement",
                            candidate=candidate,
                            old_distance=old_distance,
                            distance_ik=distance_ik,
                            distance_kj=distance_kj,
                            candidate_path=candidate_path,
                        )
                    )

                elif registrar_comparaciones_sin_mejora:
                    states.append(
                        crear_estado_floyd_warshall(
                            nodes=nodes,
                            distances=distances,
                            next_nodes=next_nodes,
                            message=(
                                f"Pasar de {i_node} a {j_node} mediante "
                                f"{k_node} costaría {candidate}; no mejora "
                                f"el valor actual ({old_distance})."
                            ),
                            phase="iteration",
                            processed_intermediates=processed_intermediates,
                            current_k_index=k_index,
                            total_k=len(nodes),
                            total_updates=total_updates,
                            updates_for_k=updates_for_k,
                            active_i=i_node,
                            active_j=j_node,
                            active_k=k_node,
                            action="no_improvement",
                            candidate=candidate,
                            old_distance=old_distance,
                            distance_ik=distance_ik,
                            distance_kj=distance_kj,
                            candidate_path=candidate_path,
                        )
                    )

        processed_intermediates.add(k_node)

        states.append(
            crear_estado_floyd_warshall(
                nodes=nodes,
                distances=distances,
                next_nodes=next_nodes,
                message=(
                    f"Finaliza el intermedio {k_node} con "
                    f"{updates_for_k} mejora(s)."
                ),
                phase="intermediate_end",
                processed_intermediates=processed_intermediates,
                current_k_index=k_index,
                total_k=len(nodes),
                total_updates=total_updates,
                updates_for_k=updates_for_k,
                active_k=k_node,
            )
        )

    negative_cycle_nodes = {
        node
        for node in nodes
        if distances[node][node] < 0
    }

    if negative_cycle_nodes:
        final_path = []
        path_cost = None
        final_message = (
            "Floyd-Warshall ha detectado una entrada negativa en la "
            "diagonal. Existe al menos un ciclo negativo."
        )
    else:
        final_path = reconstruir_camino_floyd(
            next_nodes=next_nodes,
            origin=origen_comparado,
            destination=destino_comparado,
        )
        path_cost = distances[origen_comparado][destino_comparado]
        final_message = (
            "Floyd-Warshall ha terminado. La matriz contiene las "
            "distancias mínimas entre todos los pares y se resalta "
            f"el camino {origen_comparado}→{destino_comparado}."
        )

    states.append(
        crear_estado_floyd_warshall(
            nodes=nodes,
            distances=distances,
            next_nodes=next_nodes,
            message=final_message,
            phase="finished",
            processed_intermediates=processed_intermediates,
            current_k_index=len(nodes),
            total_k=len(nodes),
            total_updates=total_updates,
            updates_for_k=0,
            final_path=final_path,
            negative_cycle_nodes=negative_cycle_nodes,
        )
    )

    return {
        "states": states,
        "nodes": nodes,
        "distances": distances,
        "next_nodes": next_nodes,
        "negative_cycle_nodes": negative_cycle_nodes,
        "total_updates": total_updates,
        "path": final_path,
        "path_cost": path_cost,
    }
```

La actualización central es:

```text
d[i][j] = min(
    d[i][j],
    d[i][k] + d[k][j]
)
```

Los tres niveles conceptuales son:

```text
k → vértice intermedio permitido
i → origen
j → destino
```

La alternativa se calcula mediante:

```python
candidate = distance_ik + distance_kj
```

Si:

```python
candidate < old_distance
```

se actualizan:

```python
distances[i_node][j_node] = candidate
next_nodes[i_node][j_node] = next_nodes[i_node][k_node]
```

El programa registra por defecto:

- el comienzo de cada intermedio;
- todas las mejoras;
- el final de cada intermedio;
- el resultado final.

También puede activarse:

```python
registrar_comparaciones_sin_mejora = True
```

para guardar todas las comparaciones válidas. Esto hace que el vídeo sea considerablemente más largo.

Al finalizar, los ciclos negativos se detectan mediante:

```python
distances[node][node] < 0
```

#### Comprobación con NetworkX

La implementación se compara con:

```text
nx.floyd_warshall_predecessor_and_distance
nx.negative_edge_cycle
nx.reconstruct_path
```

```python
def comprobar_con_networkx(
    grafo,
    origen,
    destino,
    resultado,
):
    """
    Compara matrices, camino y detección de ciclos con NetworkX.
    """

    predecessors_nx, distances_nx = (
        nx.floyd_warshall_predecessor_and_distance(
            grafo,
            weight="weight",
        )
    )

    negative_cycle_nx = nx.negative_edge_cycle(
        grafo,
        weight="weight",
    )

    distances_match = all(
        resultado["distances"][origin][destination]
        == distances_nx[origin][destination]
        for origin in resultado["nodes"]
        for destination in resultado["nodes"]
    )

    if negative_cycle_nx:
        path_nx = []
        cost_nx = None
    else:
        path_nx = nx.reconstruct_path(
            origen,
            destino,
            predecessors_nx,
        )
        cost_nx = distances_nx[origen][destino]

    return {
        "negative_cycle_match": (
            bool(resultado["negative_cycle_nodes"])
            == negative_cycle_nx
        ),
        "distances_match": distances_match,
        "path_match": resultado["path"] == path_nx,
        "cost_match": resultado["path_cost"] == cost_nx,
        "networkx_path": path_nx,
        "networkx_cost": cost_nx,
    }
```

Se comprueba:

- toda la matriz de distancias;
- la detección de ciclos negativos;
- el camino seleccionado;
- el coste del camino.

#### Matriz final de distancias

El símbolo `∞` indica que el destino no es alcanzable desde el origen de la fila.

| Desde / hasta | A | B | C | D | E | F | G | H | I |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 0 | 2 | 4 | 5 | 6 | 5 | 7 | 6 | 8 |
| B | ∞ | 0 | ∞ | ∞ | 4 | 3 | 5 | 4 | 6 |
| C | ∞ | -2 | 0 | ∞ | 2 | 1 | 3 | 2 | 4 |
| D | ∞ | ∞ | ∞ | 0 | ∞ | 3 | 5 | 4 | 6 |
| E | ∞ | ∞ | ∞ | ∞ | 0 | -1 | 1 | 0 | 2 |
| F | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | 2 | 1 | 3 |
| G | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | -1 | 1 |
| H | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | 2 |
| I | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 |

Para comparar con Bellman-Ford se selecciona:

```text
A → I
```

El camino mínimo es:

```text
A → C → B → E → F → G → H → I
```

con coste:

```text
8
```

El ejemplo registra `43` mejoras de la matriz.

> **Idea clave:**  
> Floyd-Warshall no parte de un único origen. Calcula simultáneamente las mejores distancias entre todos los pares al permitir progresivamente nuevos vértices intermedios.

---

### 3.5.31. Resultado visual de Floyd-Warshall

La imagen final generada por el script se encuentra en:

- [Ver `05_2_floyd_warshall.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/05_2_floyd_warshall.png)

![Estado final de Floyd-Warshall](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/05_2_floyd_warshall.png)

La parte superior muestra el mismo grafo dirigido y ponderado utilizado con Bellman-Ford.

El camino mínimo elegido para comparar ambos algoritmos aparece resaltado:

```text
A → C → B → E → F → G → H → I
```

A la izquierda aparece la fila de la matriz correspondiente al origen seleccionado. Cada tarjeta contiene:

```text
destino
distancia
siguiente vértice
```

Debajo del grafo se muestra la matriz completa de distancias entre todos los pares.

En el estado final:

- todos los vértices han sido utilizados como posibles intermedios;
- la matriz contiene los costes mínimos;
- la diagonal permanece igual a cero;
- no se detecta ningún ciclo negativo;
- el camino `A → I` tiene coste `8`.

> **Interpretación:**  
> Bellman-Ford muestra una lista de distancias desde `A`. Floyd-Warshall contiene esa misma información en la fila `A`, pero además calcula las filas correspondientes a todos los demás orígenes.

---

### 3.5.32. Vídeo o demostración visual de Floyd-Warshall

[05_2_floyd_warshall.webm](https://github.com/user-attachments/assets/539b0c14-a6cd-4a61-8e79-91dd44a7b227)

El vídeo muestra la evolución completa de la matriz desde las conexiones directas hasta las distancias mínimas entre todos los pares.

Durante la animación se observa:

1. la construcción de la matriz inicial;
2. los ceros de la diagonal;
3. los pesos de las aristas directas;
4. los valores infinitos;
5. la selección del vértice intermedio `k`;
6. la selección del origen `i`;
7. la selección del destino `j`;
8. la comparación de la ruta actual con la ruta mediante `k`;
9. el resaltado de `d[i][k]`;
10. el resaltado de `d[k][j]`;
11. el cálculo de la distancia candidata;
12. la actualización de `d[i][j]`;
13. el cambio de la matriz de siguientes;
14. el número de mejoras de cada intermedio;
15. el avance por todos los vértices intermedios;
16. la comprobación de la diagonal;
17. la reconstrucción del camino `A → I`;
18. el resaltado del camino mínimo final.

La operación visible durante cada mejora es:

```text
d[i][j] = min(
    d[i][j],
    d[i][k] + d[k][j]
)
```

Los colores permiten reconocer:

```text
Morado   → vértice intermedio k
Rojo     → origen i
Naranja  → destino j
Amarillo → valores d[i][k] y d[k][j]
Verde    → celda mejorada
Azul     → intermedio ya procesado
```

La fila de tarjetas de la izquierda permite comparar Floyd-Warshall con los algoritmos anteriores:

```text
Dijkstra y Bellman-Ford → distancia y predecesor
Floyd-Warshall          → distancia y siguiente vértice
```

Al finalizar:

- la matriz contiene las distancias mínimas entre todos los pares;
- la diagonal no contiene valores negativos;
- se han registrado `43` mejoras;
- el camino seleccionado coincide con Bellman-Ford;
- el coste final es `8`.

> **Idea visual principal:**  
> Floyd-Warshall construye las soluciones globales combinando caminos parciales. Cada nuevo intermedio puede mejorar simultáneamente numerosas parejas de origen y destino.

---

### 3.5.33. Errores comunes

| Error | Consecuencia |
|---|---|
| Aplicar Dijkstra con pesos negativos | Puede obtenerse una distancia incorrecta |
| Confundir arista negativa con ciclo negativo | Una arista negativa aislada no invalida Bellman-Ford |
| Omitir la pasada adicional de Bellman-Ford | No se detectan ciclos negativos |
| Relajar desde un vértice con distancia infinita | Pueden aparecer operaciones sin sentido |
| Realizar menos de `V - 1` pasadas sin comprobar cambios | Algunas mejoras pueden no propagarse |
| No actualizar predecesores | No pueden reconstruirse caminos |
| Interpretar una distancia afectada por ciclo negativo como finita | El resultado carece de mínimo |
| Inicializar mal la diagonal de Floyd-Warshall | Se alteran los caminos vacíos |
| Usar cero para representar ausencia de arista | Se confunde con una arista de coste cero |
| Cambiar el orden de los bucles de Floyd-Warshall | Puede romperse la interpretación dinámica |
| Actualizar una matriz sin conservar el significado de `k` | Se dificulta demostrar la corrección |
| No comprobar la diagonal final | No se detectan ciclos negativos |
| Usar Floyd-Warshall para un grafo enorme y disperso | Se desperdician tiempo y memoria |
| Ejecutar Floyd-Warshall para una única consulta | Puede ser innecesariamente costoso |
| Confundir todos los pares con un único origen | Se elige un algoritmo inadecuado |

---

### 3.5.34. Relación con optimización y planificación global

Los algoritmos de caminos mínimos pueden interpretarse como métodos de optimización discreta.

Buscan minimizar:

```text
suma de costes de las transiciones
```

sujeta a la restricción de que las aristas formen un camino válido.

Bellman-Ford utiliza relajaciones repetidas para propagar cotas superiores.

Floyd-Warshall utiliza programación dinámica para combinar soluciones de subproblemas.

En planificación global:

```text
Estado inicial
    ↓
Grafo de estados o mapa
    ↓
Algoritmo de caminos mínimos
    ↓
Secuencia de estados de menor coste
```

La calidad del resultado depende de cómo se definan los pesos.

---

### 3.5.35. Relación con Graph SLAM

Bellman-Ford y Floyd-Warshall no optimizan directamente un grafo de poses.

Graph SLAM resuelve un problema continuo de estimación:

```text
ajustar poses para reducir errores de medición
```

Los algoritmos de caminos mínimos resuelven un problema discreto:

```text
elegir una secuencia de vértices con coste mínimo
```

Ambos pueden formar parte del mismo sistema:

```text
Graph SLAM construye o corrige el mapa
    ↓
El mapa se transforma en un grafo de navegación
    ↓
Bellman-Ford, Floyd-Warshall, Dijkstra o A*
calculan rutas o tablas de costes
```

---

### 3.5.36. Resumen del apartado

Ideas principales:

- Dijkstra y A* no deben aplicarse directamente con pesos negativos.
- Bellman-Ford calcula caminos mínimos desde un origen.
- Bellman-Ford admite pesos negativos.
- Bellman-Ford relaja todas las aristas repetidamente.
- Se necesitan como máximo `|V| - 1` pasadas.
- Una pasada sin cambios permite terminar anticipadamente.
- Una pasada adicional detecta ciclos negativos alcanzables.
- Un ciclo negativo permite reducir el coste indefinidamente.
- Bellman-Ford tiene complejidad `O(VE)`.
- Floyd-Warshall calcula caminos mínimos entre todos los pares.
- Floyd-Warshall utiliza una matriz de distancias.
- Su actualización central compara una ruta directa con una ruta mediante `k`.
- Floyd-Warshall utiliza programación dinámica.
- Puede reconstruir caminos mediante una matriz de siguientes.
- Una diagonal negativa revela ciclos negativos.
- Floyd-Warshall tiene complejidad `O(V³)`.
- Bellman-Ford es apropiado para un origen con pesos negativos.
- Floyd-Warshall es apropiado para muchas consultas en grafos pequeños o medianos.
- En robótica pueden utilizarse para planificación global, tablas de costes y diagnóstico de modelos.

---

### 3.5.37. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, pesos y predecesores |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Trabaja con grafos dirigidos y ponderados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce caminos y ciclos necesarios para entender ciclos negativos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Bellman-Ford utiliza listas de aristas y Floyd-Warshall matrices |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Permite comparar pesos no negativos con pesos negativos |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* utiliza heurística; Bellman-Ford y Floyd-Warshall no |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | Las distancias pueden utilizarse en planificación global |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Los estados y transiciones pueden modelarse con costes |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#61-introducción-a-slam) | El mapa estimado puede convertirse en un grafo de navegación |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Contrasta optimización de poses con caminos mínimos |

---

### 3.5.38. Siguiente lectura recomendada

Después de estudiar Bellman-Ford y Floyd-Warshall, las siguientes lecturas recomendadas son:

1. [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal)  
   Para estudiar cómo conectar todos los vértices con coste total mínimo.

2. [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas)  
   Para gestionar conjuntos disjuntos y detectar conexiones.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para aplicar caminos mínimos a mapas de robots.

4. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento)  
   Para conectar los algoritmos con espacios de estados y trayectorias.

> **Idea de continuidad:**  
> Los caminos mínimos optimizan una ruta entre vértices. Los árboles de expansión mínima estudiarán un problema diferente: conectar todos los vértices reduciendo el coste total de la estructura.

---

<a id="3-6-arboles-de-expansion-minima-prim-y-kruskal"></a>

## 3.6. Árboles de expansión mínima: Prim y Kruskal

Un **árbol de expansión mínima** permite conectar todos los vértices de un grafo ponderado utilizando un subconjunto de sus aristas cuyo coste total sea el menor posible.

La estructura obtenida debe cumplir simultáneamente tres condiciones:

1. contiene todos los vértices del grafo;
2. permanece conectada;
3. no contiene ciclos.

Si el grafo tiene `|V|` vértices, cualquier árbol de expansión contiene exactamente:

```text
|V| - 1
```

aristas.

Entre todos los árboles de expansión posibles, se busca aquel cuya suma de pesos sea mínima.

Los dos algoritmos clásicos estudiados en este apartado son:

- **Prim**, que hace crecer un único árbol desde un vértice inicial;
- **Kruskal**, que ordena las aristas y une progresivamente componentes diferentes.

> **Idea principal:**  
> No se busca el camino más barato entre dos vértices concretos. Se busca una estructura que conecte todos los vértices con el menor coste total y sin formar ciclos.

---

### 3.6.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    MST["3.6. Árboles de expansión mínima"]

    SEC3 --> MST

    MST --> BASE["Árbol de expansión"]
    MST --> PROP["Propiedades de corte y ciclo"]
    MST --> PRIM["Algoritmo de Prim"]
    MST --> KRUSKAL["Algoritmo de Kruskal"]
    MST --> UF["Union-Find"]
    MST --> COMP["Comparación"]
    MST --> APP["Aplicaciones"]
    MST --> CODE["Código, imagen y vídeo"]

    PRIM --> FRONT["Frontera del árbol"]
    KRUSKAL --> SORT["Ordenación de aristas"]
    UF --> CYCLE["Detección de ciclos"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,MST section;
    class BASE,PROP,PRIM,KRUSKAL,UF,COMP,APP,CODE,FRONT,SORT,CYCLE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click MST "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal" "Ir a 3.6. Árboles de expansión mínima"
    click BASE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#364-qué-es-un-árbol-de-expansión" "Ir a 3.6.4. Qué es un árbol de expansión"
    click PROP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3610-propiedad-del-corte" "Ir a 3.6.10. Propiedad del corte"
    click PRIM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3613-algoritmo-de-prim" "Ir a 3.6.13. Algoritmo de Prim"
    click KRUSKAL "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3619-algoritmo-de-kruskal" "Ir a 3.6.19. Algoritmo de Kruskal"
    click UF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3621-union-find-en-kruskal" "Ir a 3.6.21. Union-Find en Kruskal"
    click COMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3625-comparación-entre-prim-y-kruskal" "Ir a 3.6.25. Comparación"
    click APP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3626-aplicaciones-generales" "Ir a 3.6.26. Aplicaciones"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3629-código-del-apartado" "Ir a 3.6.29. Código del apartado"
```

---

### 3.6.2. Objetivo del apartado

El objetivo de este apartado es comprender qué es un árbol de expansión mínima y cómo lo construyen Prim y Kruskal.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué diferencia existe entre un árbol y un árbol de expansión?
- ¿Por qué un árbol de expansión tiene `|V| - 1` aristas?
- ¿Qué significa minimizar el coste total de conexión?
- ¿En qué se diferencia un árbol de expansión mínima de un camino mínimo?
- ¿Cuándo existe un árbol de expansión?
- ¿Puede haber varios árboles de expansión mínima?
- ¿Qué es una arista segura?
- ¿Qué expresa la propiedad del corte?
- ¿Qué expresa la propiedad del ciclo?
- ¿Cómo hace crecer Prim un único árbol?
- ¿Qué contiene la frontera de Prim?
- ¿Cómo procesa Kruskal las aristas?
- ¿Cómo detecta Kruskal que una arista formaría un ciclo?
- ¿Qué papel desempeña Union-Find?
- ¿Qué complejidad tienen ambos algoritmos?
- ¿Qué ocurre si el grafo no es conexo?
- ¿Se admiten pesos negativos?
- ¿Qué algoritmo conviene utilizar según la representación del grafo?
- ¿Cómo se aplican estos conceptos al diseño de redes y a la robótica?

---

### 3.6.3. Motivación: conectar todo con el menor coste

Supongamos que se quiere conectar un conjunto de instalaciones mediante cable.

Cada instalación es un vértice.

Cada conexión posible es una arista.

El peso representa el coste de instalar esa conexión.

Ejemplo:

```text
A ---4--- B
|         |
2         5
|         |
C ---3--- D
```

El objetivo no es encontrar una ruta entre `A` y `D`.

El objetivo es conectar:

```text
A, B, C y D
```

gastando lo mínimo posible.

No hace falta conservar todas las conexiones disponibles. Basta con seleccionar las necesarias para que cualquier instalación pueda alcanzar a las demás.

Además, una conexión redundante que forme un ciclo puede eliminarse sin perder conectividad.

Por eso la solución óptima tiene forma de árbol.

---

### 3.6.4. Qué es un árbol de expansión

Sea un grafo no dirigido y conexo:

```text
G = (V, E)
```

Un **árbol de expansión** de `G` es un subgrafo:

```text
T = (V, E_T)
```

que cumple:

```text
E_T ⊆ E
```

y además:

- contiene todos los vértices de `G`;
- es conexo;
- no contiene ciclos.

La palabra **expansión** indica que el árbol abarca o cubre todos los vértices del grafo original.

La palabra **árbol** indica que la estructura resultante es conexa y acíclica.

---

### 3.6.5. Número de aristas de un árbol de expansión

Todo árbol con `|V|` vértices tiene exactamente:

```text
|V| - 1
```

aristas.

Ejemplos:

| Vértices | Aristas de cualquier árbol |
|---:|---:|
| 1 | 0 |
| 2 | 1 |
| 3 | 2 |
| 5 | 4 |
| 10 | 9 |
| 100 | 99 |

Si una estructura conexa tiene menos de `|V| - 1` aristas, no puede conectar todos los vértices.

Si una estructura conexa tiene más de `|V| - 1` aristas, contiene al menos un ciclo.

Por tanto, en un árbol de expansión:

```text
número de aristas seleccionadas = número de vértices - 1
```

Esta igualdad es también una condición de parada útil para Prim y Kruskal.

---

### 3.6.6. Qué es un árbol de expansión mínima

En un grafo ponderado, cada arista tiene un peso:

```text
w(u, v)
```

El coste de un árbol de expansión es:

```text
coste(T) = Σ w(e)
           e ∈ T
```

Un **árbol de expansión mínima**, abreviado normalmente como **MST** por *Minimum Spanning Tree*, es un árbol de expansión cuyo coste total es menor o igual que el de cualquier otro árbol de expansión.

Formalmente:

```text
T* = arg min coste(T)
```

entre todos los árboles de expansión posibles.

El objetivo es minimizar la suma global de las aristas seleccionadas.

---

### 3.6.7. Condiciones del problema

El problema clásico de árbol de expansión mínima se define sobre un grafo:

- no dirigido;
- ponderado;
- conexo.

#### Grafo no dirigido

Una conexión:

```text
u — v
```

puede utilizarse en ambos sentidos.

#### Grafo ponderado

Cada arista tiene un coste, distancia, tiempo o medida equivalente.

#### Grafo conexo

Debe existir algún camino entre cualquier par de vértices.

Si el grafo no es conexo, no existe un único árbol que abarque todos sus vértices. En ese caso se obtiene un **bosque de expansión mínima**.

---

### 3.6.8. Diferencia entre camino mínimo y árbol de expansión mínima

Aunque ambos problemas utilizan grafos ponderados, sus objetivos son diferentes.

| Problema | Objetivo |
|---|---|
| Camino mínimo | Conectar un origen con un destino |
| Dijkstra desde un origen | Obtener distancias desde un origen |
| A* | Llegar a un objetivo guiado por una heurística |
| Árbol de expansión mínima | Conectar todos los vértices con coste total mínimo |

Un MST no garantiza que el camino entre dos vértices dentro del árbol sea el camino más corto que existía en el grafo original.

Ejemplo conceptual:

```text
A —1— B —1— C
 \         /
  \———2——/
```

Un árbol mínimo puede seleccionar:

```text
A — B — C
```

con coste total:

```text
2
```

Pero el camino entre `A` y `C` dentro del árbol cuesta:

```text
1 + 1 = 2
```

En otros ejemplos, el camino dentro del MST puede ser mayor que una arista directa descartada.

> **Conclusión:**  
> Un MST minimiza el coste total de la red, no necesariamente cada ruta individual.

---

### 3.6.9. ¿Puede haber varios árboles mínimos?

Sí.

Si existen empates entre pesos, varios árboles diferentes pueden tener el mismo coste mínimo.

Ejemplo:

```text
A —1— B
|     / |
1   1   1
| /     |
C —1— D
```

Con varios pesos iguales, pueden seleccionarse distintas combinaciones de tres aristas sin formar ciclos y obtener el mismo coste.

Si todos los pesos del grafo son diferentes, el árbol de expansión mínima es único.

La afirmación inversa no siempre es necesaria: un grafo puede tener pesos repetidos y aun así poseer un MST único.

---

### 3.6.10. Propiedad del corte

Un **corte** divide los vértices en dos conjuntos no vacíos:

```text
S
V - S
```

Una arista cruza el corte si conecta un vértice de `S` con uno de `V - S`.

La propiedad del corte afirma, de forma simplificada:

> La arista de menor peso que cruza un corte compatible con la solución parcial es segura para algún árbol de expansión mínima.

Ejemplo:

```text
S = {A, B, C}
V - S = {D, E, F}
```

Aristas que cruzan:

```text
C — D = 4
B — E = 7
A — F = 9
```

La arista:

```text
C — D = 4
```

es la más barata del corte y puede incorporarse de manera segura.

Prim aplica esta idea continuamente: el conjunto `S` contiene los vértices ya incluidos en el árbol.

Kruskal también puede interpretarse mediante cortes entre componentes diferentes.

---

### 3.6.11. Propiedad del ciclo

Supongamos que un ciclo contiene una arista cuyo peso es estrictamente mayor que el de todas las demás aristas del ciclo.

La propiedad del ciclo afirma:

> Esa arista más pesada no pertenece a ningún árbol de expansión mínima.

Ejemplo:

```text
A —2— B
|     / 
6   3
| /
C
```

El ciclo contiene pesos:

```text
2, 3, 6
```

La arista de peso `6` puede descartarse.

Al eliminarla, `A`, `B` y `C` siguen conectados mediante las otras dos aristas, y el coste total disminuye.

Kruskal evita formar ciclos precisamente porque una arista que cierra un ciclo es redundante para la conectividad.

---

### 3.6.12. Aristas seguras y solución parcial

Durante la ejecución no se conoce todavía el árbol completo.

Se mantiene un conjunto de aristas seleccionadas:

```text
A
```

Una arista es **segura** si puede añadirse sin impedir que la solución parcial se complete hasta formar algún MST.

Prim y Kruskal siguen estrategias voraces:

```text
seleccionar una arista localmente barata y segura
```

La elección voraz es correcta gracias a las propiedades del corte y del ciclo.

---

### 3.6.13. Algoritmo de Prim

Prim construye un único árbol que crece desde un vértice inicial.

Proceso conceptual:

1. elegir un vértice inicial;
2. marcarlo como incluido;
3. considerar las aristas que salen del árbol hacia vértices externos;
4. seleccionar la arista de menor peso;
5. incorporar el nuevo vértice y la arista;
6. repetir hasta incluir todos los vértices.

El conjunto de vértices incluidos permanece conectado durante toda la ejecución.

> **Idea de Prim:**  
> Hacer crecer una única región conectada añadiendo siempre la conexión más barata hacia el exterior.

---

### 3.6.14. Frontera de Prim

Sea:

```text
S = vértices ya incluidos
```

La frontera contiene las aristas:

```text
(u, v)
```

tales que:

```text
u ∈ S
v ∉ S
```

Solo estas aristas pueden añadir un vértice nuevo sin desconectar el árbol.

Ejemplo:

```text
S = {A, C}
```

Aristas de frontera:

```text
A — B
A — D
C — B
C — E
```

No se consideran como candidatas:

- aristas cuyos dos extremos están dentro de `S`;
- aristas cuyos dos extremos están fuera de `S`.

---

### 3.6.15. Cola de prioridad en Prim

Una implementación eficiente utiliza una cola de prioridad.

Cada entrada puede contener:

```text
(peso, origen, destino)
```

La cola devuelve la arista de frontera con menor peso.

Cuando una arista conecta dos vértices ya incluidos, su entrada queda obsoleta y se descarta.

Otra implementación mantiene para cada vértice externo:

```text
clave[v] = menor peso conocido para conectarlo al árbol
padre[v] = vértice que proporciona esa conexión
```

En este formato, la cola almacena:

```text
(clave[v], v)
```

Este segundo enfoque recuerda a Dijkstra, pero la interpretación de la clave es diferente.

---

### 3.6.16. Prim frente a Dijkstra

Prim y Dijkstra pueden parecer similares porque ambos:

- comienzan en un vértice;
- utilizan una cola de prioridad;
- añaden un vértice en cada iteración;
- mantienen padres o predecesores.

Sin embargo, su prioridad representa cantidades diferentes.

#### Dijkstra

```text
prioridad[v] =
distancia acumulada desde el origen hasta v
```

#### Prim

```text
prioridad[v] =
peso de la arista más barata que conecta v con el árbol
```

Ejemplo:

```text
origen → ... → u —peso— v
```

Dijkstra utiliza:

```text
distancia[u] + peso(u, v)
```

Prim utiliza únicamente:

```text
peso(u, v)
```

> Prim minimiza el coste total del árbol.  
> Dijkstra minimiza distancias acumuladas desde un origen.

---

### 3.6.17. Pseudocódigo de Prim

Versión basada en aristas de frontera:

```text
PRIM(grafo, inicio):

    incluidos = {inicio}
    arbol = []
    coste_total = 0

    insertar en la cola
    todas las aristas que salen de inicio

    mientras la cola no esté vacía
    y falten vértices por incluir:

        (peso, u, v) =
            extraer arista de menor peso

        si v ya está incluido:
            continuar

        añadir (u, v) al árbol
        añadir v a incluidos
        coste_total += peso

        para cada vecino x de v:

            si x no está incluido:
                insertar (peso(v, x), v, x)

    devolver arbol y coste_total
```

Si el grafo es conexo, el resultado contiene:

```text
|V| - 1
```

aristas.

---

### 3.6.18. Ejemplo paso a paso de Prim

Consideremos:

```text
A —6— B
| \    |
2  7   5
|   \  |
C —4— D —1— E
 \3
  B
```

Usaremos las aristas:

| Arista | Peso |
|---|---:|
| A—B | 6 |
| A—C | 2 |
| A—D | 7 |
| B—C | 3 |
| B—E | 5 |
| C—D | 4 |
| D—E | 1 |
| D—F | 9 |
| E—F | 11 |

Inicio:

```text
A
```

#### Paso 1

Frontera:

```text
A—C = 2
A—B = 6
A—D = 7
```

Se elige:

```text
A—C = 2
```

#### Paso 2

Vértices incluidos:

```text
A, C
```

Candidatas relevantes:

```text
C—B = 3
C—D = 4
A—B = 6
A—D = 7
```

Se elige:

```text
C—B = 3
```

#### Paso 3

Incluidos:

```text
A, B, C
```

Candidatas:

```text
C—D = 4
B—E = 5
A—D = 7
```

Se elige:

```text
C—D = 4
```

#### Paso 4

Incluidos:

```text
A, B, C, D
```

Candidatas:

```text
D—E = 1
B—E = 5
D—F = 9
```

Se elige:

```text
D—E = 1
```

#### Paso 5

Incluidos:

```text
A, B, C, D, E
```

Para conectar `F`:

```text
D—F = 9
E—F = 11
```

Se elige:

```text
D—F = 9
```

Árbol obtenido:

```text
A—C
C—B
C—D
D—E
D—F
```

Coste:

```text
2 + 3 + 4 + 1 + 9 = 19
```

---

### 3.6.19. Algoritmo de Kruskal

Kruskal no comienza en un vértice concreto.

Inicialmente, cada vértice es una componente independiente.

Proceso:

1. ordenar todas las aristas de menor a mayor peso;
2. examinar las aristas en ese orden;
3. añadir una arista si conecta dos componentes diferentes;
4. rechazarla si sus extremos ya están conectados;
5. detenerse cuando se hayan seleccionado `|V| - 1` aristas.

Al principio existe un bosque:

```text
{A} {B} {C} {D} ...
```

Las componentes se van fusionando hasta formar un único árbol.

> **Idea de Kruskal:**  
> Seleccionar globalmente las aristas más baratas que no formen ciclos.

---

### 3.6.20. Ordenación de aristas en Kruskal

La lista de aristas se ordena por peso:

```text
peso menor → peso mayor
```

Ejemplo:

```text
D—E = 1
A—C = 2
B—C = 3
C—D = 4
B—E = 5
A—B = 6
A—D = 7
D—F = 9
E—F = 11
```

Kruskal examina exactamente ese orden.

Las aristas con el mismo peso pueden procesarse en distintos órdenes. Esto puede producir árboles diferentes con el mismo coste mínimo.

---

### 3.6.21. Union-Find en Kruskal

Kruskal necesita responder repetidamente:

```text
¿u y v pertenecen ya a la misma componente?
```

Si la respuesta es sí, añadir `u—v` formaría un ciclo.

La estructura **Union-Find**, también llamada **Disjoint Set Union**, ofrece dos operaciones principales.

#### `find(x)`

Devuelve el representante de la componente que contiene a `x`.

#### `union(x, y)`

Fusiona las componentes de `x` e `y`.

Criterio:

```text
si find(u) != find(v):
    seleccionar arista
    union(u, v)
si no:
    rechazar arista
```

Union-Find se estudiará con más detalle en el siguiente apartado.

---

### 3.6.22. Compresión de caminos y unión por rango

Union-Find puede optimizarse mediante dos técnicas.

#### Compresión de caminos

Al ejecutar:

```text
find(x)
```

los nodos visitados apuntan directamente al representante.

Esto aplana la estructura.

#### Unión por rango o tamaño

La componente más pequeña se conecta debajo de la más grande.

Esto evita árboles internos demasiado profundos.

Con ambas optimizaciones, las operaciones tienen un coste amortizado casi constante:

```text
O(α(V))
```

donde `α` es la función inversa de Ackermann, que crece extremadamente despacio.

---

### 3.6.23. Pseudocódigo de Kruskal

```text
KRUSKAL(grafo):

    aristas_ordenadas =
        ordenar aristas por peso ascendente

    crear una componente para cada vértice

    arbol = []
    coste_total = 0

    para cada arista (u, v, peso)
    en aristas_ordenadas:

        si find(u) != find(v):

            añadir (u, v) al árbol
            coste_total += peso

            union(u, v)

        si tamaño(arbol) == |V| - 1:
            terminar

    devolver arbol y coste_total
```

La condición:

```text
find(u) != find(v)
```

garantiza que la arista seleccionada no cierre un ciclo.

---

### 3.6.24. Ejemplo paso a paso de Kruskal

Con las aristas anteriores:

```text
D—E = 1
A—C = 2
B—C = 3
C—D = 4
B—E = 5
A—B = 6
A—D = 7
D—F = 9
E—F = 11
```

#### Estado inicial

```text
{A} {B} {C} {D} {E} {F}
```

#### Arista `D—E = 1`

Componentes diferentes.

Se selecciona:

```text
{D, E}
```

#### Arista `A—C = 2`

Componentes diferentes.

Se selecciona:

```text
{A, C}
```

#### Arista `B—C = 3`

`B` y `C` están en componentes diferentes.

Se selecciona:

```text
{A, B, C}
```

#### Arista `C—D = 4`

Une:

```text
{A, B, C}
```

con:

```text
{D, E}
```

Se selecciona:

```text
{A, B, C, D, E}
```

#### Arista `B—E = 5`

Ambos extremos ya pertenecen a la misma componente.

Se rechaza porque formaría un ciclo.

#### Aristas `A—B = 6` y `A—D = 7`

También se rechazan por formar ciclos.

#### Arista `D—F = 9`

`F` sigue aislado.

Se selecciona.

Resultado:

```text
D—E
A—C
B—C
C—D
D—F
```

Coste total:

```text
1 + 2 + 3 + 4 + 9 = 19
```

El resultado coincide con Prim.

---

### 3.6.25. Comparación entre Prim y Kruskal

| Característica | Prim | Kruskal |
|---|---|---|
| Estrategia | Hace crecer un árbol | Fusiona componentes |
| Inicio | Necesita vértice inicial | No necesita inicio |
| Elección | Menor arista de la frontera | Menor arista global segura |
| Estructura principal | Cola de prioridad | Ordenación + Union-Find |
| Estado intermedio | Un árbol conectado | Un bosque |
| Detección de ciclos | Evita destinos ya incluidos | Compara componentes |
| Grafos densos | Puede ser muy conveniente | Debe ordenar muchas aristas |
| Grafos dispersos | También eficiente con heap | Suele ser muy natural |
| Resultado | MST | MST |
| Coste final | El mismo mínimo | El mismo mínimo |

#### Cuándo puede ser más natural Prim

- grafo representado mediante listas de adyacencia;
- se desea crecer desde una región concreta;
- grafo relativamente denso;
- ya existe una cola de prioridad disponible.

#### Cuándo puede ser más natural Kruskal

- se dispone de una lista de aristas;
- el grafo es disperso;
- las aristas pueden ordenarse fácilmente;
- se quiere mostrar explícitamente la evolución de las componentes;
- ya se dispone de Union-Find.

---

### 3.6.26. Aplicaciones generales

Los árboles de expansión mínima aparecen en problemas de diseño de redes.

#### Redes de comunicación

Conectar edificios, routers o estaciones reduciendo la longitud total de cable.

#### Redes eléctricas

Seleccionar conexiones que unan todos los puntos con un coste global pequeño.

#### Carreteras y caminos

Diseñar una red básica de conexión entre poblaciones.

#### Tuberías

Unir depósitos, plantas y puntos de distribución.

#### Redes de sensores

Conectar sensores reduciendo consumo o longitud total de enlace.

#### Clustering

Kruskal está relacionado con el clustering jerárquico de enlace simple.

Si se construye un MST y se eliminan las aristas más pesadas, aparecen grupos separados.

#### Procesamiento de imágenes

Algunas técnicas representan píxeles o regiones como vértices y utilizan árboles mínimos para segmentación.

#### Aproximaciones

Un MST puede formar parte de algoritmos aproximados para otros problemas, como algunas variantes del viajante.

---

### 3.6.27. Aplicaciones en robótica

En robótica, un MST puede utilizarse para construir una estructura de conexión global barata.

Ejemplos:

- conectar una red de sensores desplegados;
- elegir enlaces mínimos entre balizas;
- diseñar una red de comunicación entre robots;
- organizar puntos de interés;
- construir una estructura básica sobre un mapa topológico;
- reducir redundancia en un conjunto de conexiones;
- planificar una visita aproximada a múltiples regiones;
- crear jerarquías de agrupación espacial;
- seleccionar enlaces para una red de carga o mantenimiento.

Ejemplo conceptual:

```text
Robots o estaciones
        ↓
Grafo completo de conexiones posibles
        ↓
Peso = distancia, energía o coste
        ↓
Prim o Kruskal
        ↓
Red conectada de coste total mínimo
```

Debe recordarse que el MST no optimiza el tiempo de viaje entre cada pareja.

Puede producir rutas internas largas aunque el coste total de la infraestructura sea mínimo.

---

### 3.6.28. Ejemplo comparativo previsto

Para el futuro código del apartado se utilizará un grafo ponderado con suficientes aristas alternativas para mostrar:

- aristas seleccionadas;
- aristas rechazadas;
- ciclos evitados;
- cola de prioridad de Prim;
- componentes de Kruskal;
- coste acumulado;
- mismo resultado final por ambos algoritmos.

La comparación ideal tendrá dos procesos sobre el mismo grafo:

```text
Prim
    ↓
crece desde un origen

Kruskal
    ↓
fusiona componentes
```

Ambos deberán terminar con:

```text
|V| - 1 aristas
```

y el mismo coste mínimo.

El árbol concreto puede diferir si existen pesos repetidos.

---

### 3.6.29. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `06_arbol_expansion_minima_prim_kruskal.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.py)

El script está guardado en:

```text
Grafos/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.py
```

El mismo grafo ponderado se utiliza para ejecutar **Prim** y **Kruskal**. De esta forma, ambos algoritmos pueden compararse sobre exactamente las mismas conexiones y los mismos pesos.

El script realiza las siguientes tareas:

1. crea un grafo no dirigido, conexo y ponderado;
2. valida que el problema admita un único árbol de expansión;
3. ejecuta Prim desde el vértice `A`;
4. mantiene las claves, padres y cola de prioridad de Prim;
5. ejecuta Kruskal sobre las aristas ordenadas;
6. utiliza Union-Find para gestionar las componentes;
7. registra las aristas seleccionadas y rechazadas;
8. calcula el coste acumulado;
9. comprueba que ambos algoritmos obtienen `|V| - 1` aristas;
10. compara los resultados con NetworkX;
11. crea un estado final común para contrastar ambos procesos.

En este apartado solo se hace referencia al script que crea el grafo y calcula los árboles de expansión mínima. No se incluye el código encargado de dibujar la animación.

#### Creación del grafo ponderado

La función `crear_grafo_mst()` construye el grafo no dirigido:

```python
def crear_grafo_mst():
    """
    Crea un grafo no dirigido y ponderado para comparar Prim y Kruskal.

    Todos los pesos son distintos. Por tanto, el árbol de expansión
    mínima es único y ambos algoritmos deben seleccionar exactamente
    las mismas aristas, aunque lo hagan en un orden diferente.
    """

    grafo = nx.Graph()

    grafo.add_weighted_edges_from([
        ("E", "F", 1),
        ("B", "C", 2),
        ("F", "G", 3),
        ("A", "C", 4),
        ("H", "I", 5),
        ("C", "D", 6),
        ("G", "I", 7),
        ("B", "E", 8),
        ("I", "J", 9),

        ("C", "E", 10),
        ("D", "F", 11),
        ("F", "H", 12),
        ("A", "B", 13),
        ("D", "G", 15),
        ("E", "H", 16),
        ("C", "F", 17),
        ("F", "I", 18),
        ("A", "D", 19),
        ("H", "J", 20),
        ("G", "J", 21),
    ])

    return grafo
```

El grafo contiene diez vértices:

```text
A, B, C, D, E, F, G, H, I, J
```

y veinte conexiones posibles.

Todos los pesos son distintos. Por ello, el árbol de expansión mínima es único: Prim y Kruskal deben terminar seleccionando exactamente las mismas aristas, aunque puedan hacerlo en distinto orden.

Las nueve aristas de menor peso no forman ciclos y conectan los diez vértices:

```text
E—F = 1
B—C = 2
F—G = 3
A—C = 4
H—I = 5
C—D = 6
G—I = 7
B—E = 8
I—J = 9
```

#### Validación del grafo

La función `validar_grafo_mst()` comprueba las condiciones del problema clásico:

```python
def validar_grafo_mst(grafo):
    """
    Comprueba las condiciones del problema clásico de MST.
    """

    if grafo.is_directed():
        raise ValueError(
            "Prim y Kruskal se aplican aquí a un grafo no dirigido."
        )

    if grafo.number_of_nodes() == 0:
        raise ValueError("El grafo no puede estar vacío.")

    if not nx.is_connected(grafo):
        raise ValueError(
            "El grafo debe ser conexo para obtener un único árbol "
            "de expansión. En otro caso se obtendría un bosque."
        )
```

Se exige que el grafo sea:

- no dirigido;
- no vacío;
- conexo.

Si el grafo no fuese conexo, no existiría un único árbol que abarcase todos los vértices. En ese caso habría que calcular un bosque de expansión mínima.

---

#### Cola visible de Prim

Prim utiliza internamente un montículo que puede conservar entradas antiguas. La función `crear_cola_visible_prim()` genera una versión limpia para cada estado:

```python
def crear_cola_visible_prim(
    grafo,
    incluidos,
    claves,
    padres,
):
    """
    Construye una cola limpia con la mejor conexión de cada vértice externo.

    El montículo interno puede contener entradas antiguas. Para visualizar
    Prim se muestra únicamente la mejor arista actual de cada vértice que
    todavía no ha sido incluido.
    """

    cola = []

    for destino in grafo.nodes():
        if destino in incluidos:
            continue

        padre = padres.get(destino)
        clave = claves.get(destino, float("inf"))

        if padre is not None and clave != float("inf"):
            cola.append((clave, padre, destino))

    return sorted(cola)
```

Cada entrada tiene la forma:

```text
(clave, padre, destino)
```

La `clave` no representa una distancia acumulada desde el origen. Representa el peso de la arista más barata conocida que conecta el vértice externo con el árbol actual.

Esta diferencia permite comparar Prim con Dijkstra:

```text
Dijkstra → prioridad = distancia acumulada desde el origen
Prim     → prioridad = peso de la conexión más barata con el árbol
```

#### Registro de estados de Prim

La función `crear_estado_prim()` almacena una copia independiente de cada paso:

```python
def crear_estado_prim(
    grafo,
    incluidos,
    seleccionadas,
    rechazadas,
    claves,
    padres,
    coste_total,
    mensaje,
    actual=None,
    arista_activa=None,
    accion=None,
):
    """
    Crea una copia independiente de un estado de Prim.
    """

    return {
        "algorithm": "prim",
        "included": set(incluidos),
        "selected_edges": list(seleccionadas),
        "rejected_edges": list(rechazadas),
        "keys": dict(claves),
        "parents": dict(padres),
        "priority_queue": crear_cola_visible_prim(
            grafo=grafo,
            incluidos=incluidos,
            claves=claves,
            padres=padres,
        ),
        "current_node": actual,
        "active_edge": arista_activa,
        "action": accion,
        "total_cost": coste_total,
        "message": mensaje,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `included` | Vértices incorporados al árbol |
| `selected_edges` | Aristas seleccionadas |
| `rejected_edges` | Entradas obsoletas o descartadas |
| `keys` | Mejor peso conocido para conectar cada vértice |
| `parents` | Vértice que proporciona esa conexión |
| `priority_queue` | Frontera visible ordenada |
| `current_node` | Vértice actual |
| `active_edge` | Arista examinada |
| `action` | Tipo de paso |
| `total_cost` | Coste acumulado |
| `message` | Explicación del estado |

#### Ejecución de Prim

La función principal de Prim es `ejecutar_prim_por_pasos()`:

```python
def ejecutar_prim_por_pasos(
    grafo,
    inicio,
):
    """
    Ejecuta Prim con una cola de prioridad y registra sus estados.

    La clave de un vértice es el peso de la arista más barata conocida
    que lo conecta con el árbol actual. No es una distancia acumulada.
    """

    validar_grafo_mst(grafo)

    if inicio not in grafo:
        raise ValueError(
            f"El vértice inicial {inicio!r} no existe en el grafo."
        )

    incluidos = {inicio}
    seleccionadas = []
    rechazadas = []
    coste_total = 0

    claves = {
        nodo: float("inf")
        for nodo in grafo.nodes()
    }
    padres = {
        nodo: None
        for nodo in grafo.nodes()
    }

    claves[inicio] = 0

    # Entradas internas: (peso, origen, destino).
    cola = []
    estados = []

    estados.append(
        crear_estado_prim(
            grafo=grafo,
            incluidos=incluidos,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            claves=claves,
            padres=padres,
            coste_total=coste_total,
            actual=inicio,
            accion="initial",
            mensaje=(
                f"Prim comienza en {inicio}. El árbol contiene un único "
                "vértice y todavía no tiene aristas."
            ),
        )
    )

    # Inicializa la frontera del vértice de inicio.
    for vecino in sorted(grafo.neighbors(inicio)):
        peso = grafo[inicio][vecino].get("weight", 1)

        if peso < claves[vecino]:
            claves[vecino] = peso
            padres[vecino] = inicio
            heapq.heappush(
                cola,
                (peso, inicio, vecino),
            )

            estados.append(
                crear_estado_prim(
                    grafo=grafo,
                    incluidos=incluidos,
                    seleccionadas=seleccionadas,
                    rechazadas=rechazadas,
                    claves=claves,
                    padres=padres,
                    coste_total=coste_total,
                    actual=inicio,
                    arista_activa=(inicio, vecino),
                    accion="frontier_update",
                    mensaje=(
                        f"{inicio}—{vecino} entra en la frontera con "
                        f"peso {peso}. La clave de {vecino} pasa a {peso}."
                    ),
                )
            )

    while cola and len(incluidos) < grafo.number_of_nodes():
        peso, origen, destino = heapq.heappop(cola)

        es_entrada_valida = (
            destino not in incluidos
            and padres[destino] == origen
            and claves[destino] == peso
        )

        if not es_entrada_valida:
            rechazadas.append((origen, destino))

            estados.append(
                crear_estado_prim(
                    grafo=grafo,
                    incluidos=incluidos,
                    seleccionadas=seleccionadas,
                    rechazadas=rechazadas,
                    claves=claves,
                    padres=padres,
                    coste_total=coste_total,
                    actual=destino,
                    arista_activa=(origen, destino),
                    accion="stale",
                    mensaje=(
                        f"Se descarta {origen}—{destino} con peso {peso}: "
                        "la entrada está obsoleta o su destino ya está "
                        "incluido en el árbol."
                    ),
                )
            )
            continue

        incluidos.add(destino)
        seleccionadas.append((origen, destino))
        coste_total += peso

        estados.append(
            crear_estado_prim(
                grafo=grafo,
                incluidos=incluidos,
                seleccionadas=seleccionadas,
                rechazadas=rechazadas,
                claves=claves,
                padres=padres,
                coste_total=coste_total,
                actual=destino,
                arista_activa=(origen, destino),
                accion="accepted",
                mensaje=(
                    f"Prim selecciona {origen}—{destino} con peso {peso}. "
                    f"{destino} se incorpora al árbol y el coste acumulado "
                    f"pasa a {coste_total}."
                ),
            )
        )

        # Actualiza las mejores conexiones de los vértices externos.
        for vecino in sorted(grafo.neighbors(destino)):
            if vecino in incluidos:
                continue

            peso_vecino = grafo[destino][vecino].get("weight", 1)
            clave_anterior = claves[vecino]

            if peso_vecino < clave_anterior:
                claves[vecino] = peso_vecino
                padres[vecino] = destino

                heapq.heappush(
                    cola,
                    (peso_vecino, destino, vecino),
                )

                estados.append(
                    crear_estado_prim(
                        grafo=grafo,
                        incluidos=incluidos,
                        seleccionadas=seleccionadas,
                        rechazadas=rechazadas,
                        claves=claves,
                        padres=padres,
                        coste_total=coste_total,
                        actual=destino,
                        arista_activa=(destino, vecino),
                        accion="frontier_update",
                        mensaje=(
                            f"Mejora la conexión de {vecino}: su clave "
                            f"pasa de {clave_anterior} a {peso_vecino} y "
                            f"su padre pasa a ser {destino}."
                        ),
                    )
                )
            else:
                estados.append(
                    crear_estado_prim(
                        grafo=grafo,
                        incluidos=incluidos,
                        seleccionadas=seleccionadas,
                        rechazadas=rechazadas,
                        claves=claves,
                        padres=padres,
                        coste_total=coste_total,
                        actual=destino,
                        arista_activa=(destino, vecino),
                        accion="no_improvement",
                        mensaje=(
                            f"{destino}—{vecino} pesa {peso_vecino}; "
                            f"no mejora la clave actual de {vecino} "
                            f"({clave_anterior})."
                        ),
                    )
                )

    if len(incluidos) != grafo.number_of_nodes():
        raise RuntimeError(
            "Prim no pudo abarcar todos los vértices."
        )

    estados.append(
        crear_estado_prim(
            grafo=grafo,
            incluidos=incluidos,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            claves=claves,
            padres=padres,
            coste_total=coste_total,
            actual=None,
            accion="finished",
            mensaje=(
                "Prim ha terminado: todos los vértices están incluidos, "
                f"se han seleccionado {len(seleccionadas)} aristas y el "
                f"coste total es {coste_total}."
            ),
        )
    )

    return {
        "states": estados,
        "edges": seleccionadas,
        "rejected_edges": rechazadas,
        "total_cost": coste_total,
        "parents": padres,
        "keys": claves,
    }
```

El algoritmo comienza en:

```text
A
```

Inicialmente:

```text
incluidos = {A}
coste total = 0
```

Prim introduce en la frontera las aristas que conectan `A` con vértices externos.

Cuando extrae una entrada del montículo, comprueba que siga siendo válida:

```python
es_entrada_valida = (
    destino not in incluidos
    and padres[destino] == origen
    and claves[destino] == peso
)
```

Si la entrada es válida:

- se incorpora el vértice de destino;
- se selecciona la arista;
- se suma su peso;
- se actualizan las conexiones de los vértices externos.

Si aparece una conexión más barata hacia un vecino:

```python
if peso_vecino < clave_anterior:
```

se actualizan:

```python
claves[vecino] = peso_vecino
padres[vecino] = destino
```

Prim termina cuando todos los vértices están incluidos.

El orden de selección del ejemplo es:

```text
A—C
C—B
C—D
B—E
E—F
F—G
G—I
I—H
I—J
```

El coste acumulado evoluciona así:

```text
4 → 6 → 12 → 20 → 21 → 24 → 31 → 36 → 45
```

---

#### Estructura Union-Find

Kruskal utiliza la clase `UnionFind` para saber si dos vértices pertenecen a la misma componente:

```python
class UnionFind:
    """
    Estructura de conjuntos disjuntos con compresión de caminos y rango.
    """

    def __init__(self, elementos):
        self.parent = {
            elemento: elemento
            for elemento in elementos
        }
        self.rank = {
            elemento: 0
            for elemento in elementos
        }

    def find(self, elemento):
        """
        Devuelve el representante de la componente de ``elemento``.
        """

        if self.parent[elemento] != elemento:
            self.parent[elemento] = self.find(
                self.parent[elemento]
            )

        return self.parent[elemento]

    def union(self, primero, segundo):
        """
        Une dos componentes. Devuelve False si ya eran la misma.
        """

        raiz_primera = self.find(primero)
        raiz_segunda = self.find(segundo)

        if raiz_primera == raiz_segunda:
            return False

        if self.rank[raiz_primera] < self.rank[raiz_segunda]:
            raiz_primera, raiz_segunda = (
                raiz_segunda,
                raiz_primera,
            )

        self.parent[raiz_segunda] = raiz_primera

        if self.rank[raiz_primera] == self.rank[raiz_segunda]:
            self.rank[raiz_primera] += 1

        return True

    def obtener_componentes(self):
        """
        Devuelve las componentes actuales como listas ordenadas.
        """

        grupos = {}

        for elemento in self.parent:
            raiz = self.find(elemento)
            grupos.setdefault(raiz, []).append(elemento)

        componentes = [
            tuple(sorted(grupo))
            for grupo in grupos.values()
        ]

        return sorted(componentes)

    def obtener_mapa_canonico(self):
        """
        Asigna a cada vértice la menor etiqueta de su componente.

        Se usa para que la representación visual sea estable y legible.
        """

        mapa = {}

        for componente in self.obtener_componentes():
            etiqueta = min(componente)

            for nodo in componente:
                mapa[nodo] = etiqueta

        return mapa
```

La estructura implementa:

```text
find(x)
union(x, y)
```

y utiliza:

- compresión de caminos;
- unión por rango.

La operación:

```python
find(u) == find(v)
```

indica que `u` y `v` ya están conectados. Añadir su arista formaría un ciclo.

La función `obtener_componentes()` permite observar cómo el bosque inicial se va fusionando.

#### Ordenación de las aristas

Kruskal examina las aristas de menor a mayor peso:

```python
def obtener_aristas_ordenadas(grafo):
    """
    Devuelve las aristas en orden ascendente de peso.

    Las etiquetas de los extremos se normalizan para que el desempate sea
    determinista, aunque en este ejemplo todos los pesos son distintos.
    """

    aristas = []

    for origen, destino, datos in grafo.edges(data=True):
        primero, segundo = sorted((origen, destino))

        aristas.append(
            (
                datos.get("weight", 1),
                primero,
                segundo,
            )
        )

    return sorted(aristas)
```

La representación utilizada es:

```text
(peso, extremo menor, extremo mayor)
```

La normalización de los extremos hace que el orden sea determinista.

#### Registro de estados de Kruskal

La función `crear_estado_kruskal()` almacena el bosque actual:

```python
def crear_estado_kruskal(
    union_find,
    aristas_ordenadas,
    seleccionadas,
    rechazadas,
    coste_total,
    procesadas,
    mensaje,
    arista_activa=None,
    indice_activo=None,
    accion=None,
):
    """
    Crea una copia independiente de un estado de Kruskal.
    """

    return {
        "algorithm": "kruskal",
        "component_map": union_find.obtener_mapa_canonico(),
        "components": union_find.obtener_componentes(),
        "sorted_edges": list(aristas_ordenadas),
        "selected_edges": list(seleccionadas),
        "rejected_edges": list(rechazadas),
        "total_cost": coste_total,
        "processed_count": procesadas,
        "active_edge": arista_activa,
        "active_edge_index": indice_activo,
        "action": accion,
        "message": mensaje,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `component_map` | Componente asignada a cada vértice |
| `components` | Lista de componentes actuales |
| `sorted_edges` | Aristas ordenadas por peso |
| `selected_edges` | Aristas aceptadas |
| `rejected_edges` | Aristas rechazadas por ciclo |
| `total_cost` | Coste acumulado |
| `processed_count` | Número de aristas examinadas |
| `active_edge` | Arista actual |
| `active_edge_index` | Posición dentro de la lista |
| `action` | Aceptación o rechazo |
| `message` | Explicación del paso |

#### Ejecución de Kruskal

La función principal de Kruskal es `ejecutar_kruskal_por_pasos()`:

```python
def ejecutar_kruskal_por_pasos(grafo):
    """
    Ejecuta Kruskal mediante Union-Find y registra todos los pasos.
    """

    validar_grafo_mst(grafo)

    aristas_ordenadas = obtener_aristas_ordenadas(grafo)
    union_find = UnionFind(grafo.nodes())

    seleccionadas = []
    rechazadas = []
    coste_total = 0
    estados = []

    estados.append(
        crear_estado_kruskal(
            union_find=union_find,
            aristas_ordenadas=aristas_ordenadas,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            coste_total=coste_total,
            procesadas=0,
            accion="initial",
            mensaje=(
                "Kruskal comienza con una componente independiente por "
                "vértice y las aristas ordenadas de menor a mayor peso."
            ),
        )
    )

    for indice, (peso, origen, destino) in enumerate(
        aristas_ordenadas
    ):
        raiz_origen = union_find.find(origen)
        raiz_destino = union_find.find(destino)

        if raiz_origen != raiz_destino:
            union_find.union(origen, destino)
            seleccionadas.append((origen, destino))
            coste_total += peso
            accion = "accepted"

            mensaje = (
                f"Kruskal selecciona {origen}—{destino} con peso {peso}: "
                "sus extremos pertenecían a componentes diferentes. "
                f"El coste acumulado pasa a {coste_total}."
            )
        else:
            rechazadas.append((origen, destino))
            accion = "rejected"

            mensaje = (
                f"Kruskal rechaza {origen}—{destino} con peso {peso}: "
                "sus extremos ya pertenecen a la misma componente y "
                "la arista formaría un ciclo."
            )

        estados.append(
            crear_estado_kruskal(
                union_find=union_find,
                aristas_ordenadas=aristas_ordenadas,
                seleccionadas=seleccionadas,
                rechazadas=rechazadas,
                coste_total=coste_total,
                procesadas=indice + 1,
                arista_activa=(origen, destino),
                indice_activo=indice,
                accion=accion,
                mensaje=mensaje,
            )
        )

        if len(seleccionadas) == grafo.number_of_nodes() - 1:
            break

    estados.append(
        crear_estado_kruskal(
            union_find=union_find,
            aristas_ordenadas=aristas_ordenadas,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            coste_total=coste_total,
            procesadas=(
                estados[-1]["processed_count"]
                if estados
                else 0
            ),
            accion="finished",
            mensaje=(
                "Kruskal ha terminado: todas las componentes se han "
                f"fusionado, se han seleccionado {len(seleccionadas)} "
                f"aristas y el coste total es {coste_total}."
            ),
        )
    )

    return {
        "states": estados,
        "edges": seleccionadas,
        "rejected_edges": rechazadas,
        "total_cost": coste_total,
        "components": union_find.obtener_componentes(),
    }
```

Inicialmente existe una componente por vértice:

```text
{A} {B} {C} {D} {E} {F} {G} {H} {I} {J}
```

Para cada arista ordenada se calculan los representantes:

```python
raiz_origen = union_find.find(origen)
raiz_destino = union_find.find(destino)
```

Si son distintos:

```python
if raiz_origen != raiz_destino:
```

la arista se acepta y las componentes se fusionan.

Si son iguales, la arista se rechaza porque cerraría un ciclo.

El algoritmo se detiene cuando se han seleccionado:

```text
|V| - 1 = 9
```

aristas.

En este ejemplo, las primeras nueve aristas ordenadas ya conectan todos los vértices sin formar ciclos. Por ello, Kruskal no necesita examinar las once aristas restantes.

El orden de selección de Kruskal es:

```text
E—F
B—C
F—G
A—C
H—I
C—D
G—I
B—E
I—J
```

---

#### Normalización y comparación de árboles

Como el grafo es no dirigido, una arista:

```text
A—C
```

es equivalente a:

```text
C—A
```

La función `normalizar_conjunto_aristas()` elimina esa diferencia de orientación:

```python
def normalizar_conjunto_aristas(aristas):
    """
    Normaliza una colección para comparar árboles no dirigidos.
    """

    return {
        normalizar_arista(origen, destino)
        for origen, destino in aristas
    }
```

La comprobación con NetworkX se realiza mediante:

```python
def comprobar_con_networkx(
    grafo,
    resultado_prim,
    resultado_kruskal,
):
    """
    Compara Prim y Kruskal con el MST calculado por NetworkX.
    """

    mst_networkx = nx.minimum_spanning_tree(
        grafo,
        algorithm="kruskal",
        weight="weight",
    )

    aristas_networkx = list(mst_networkx.edges())
    coste_networkx = mst_networkx.size(weight="weight")

    aristas_prim = normalizar_conjunto_aristas(
        resultado_prim["edges"]
    )
    aristas_kruskal = normalizar_conjunto_aristas(
        resultado_kruskal["edges"]
    )
    aristas_nx = normalizar_conjunto_aristas(
        aristas_networkx
    )

    return {
        "prim_cost_match": (
            resultado_prim["total_cost"] == coste_networkx
        ),
        "kruskal_cost_match": (
            resultado_kruskal["total_cost"] == coste_networkx
        ),
        "prim_edges_match": aristas_prim == aristas_nx,
        "kruskal_edges_match": aristas_kruskal == aristas_nx,
        "same_cost": (
            resultado_prim["total_cost"]
            == resultado_kruskal["total_cost"]
        ),
        "same_edges": aristas_prim == aristas_kruskal,
        "networkx_edges": aristas_networkx,
        "networkx_cost": coste_networkx,
    }
```

Se verifica que:

- el coste de Prim coincide con NetworkX;
- el coste de Kruskal coincide con NetworkX;
- las aristas de Prim coinciden con el MST de referencia;
- las aristas de Kruskal coinciden con el MST de referencia;
- Prim y Kruskal tienen el mismo coste;
- Prim y Kruskal seleccionan las mismas aristas.

#### Estado final comparativo

La función `crear_estado_comparacion()` construye el resumen común:

```python
def crear_estado_comparacion(
    grafo,
    resultado_prim,
    resultado_kruskal,
    comprobacion,
):
    """
    Crea el estado final que resume ambos algoritmos.
    """

    aristas_prim_normalizadas = normalizar_conjunto_aristas(
        resultado_prim["edges"]
    )
    aristas_kruskal_normalizadas = normalizar_conjunto_aristas(
        resultado_kruskal["edges"]
    )

    comunes_normalizadas = (
        aristas_prim_normalizadas
        & aristas_kruskal_normalizadas
    )

    aristas_comunes = []

    for origen, destino in resultado_prim["edges"]:
        if normalizar_arista(origen, destino) in comunes_normalizadas:
            aristas_comunes.append((origen, destino))

    aristas_comunes_ponderadas = sorted(
        (
            grafo[origen][destino].get("weight", 1),
            min(origen, destino),
            max(origen, destino),
        )
        for origen, destino in aristas_comunes
    )

    return {
        "algorithm": "comparison",
        "prim_edges": list(resultado_prim["edges"]),
        "kruskal_edges": list(resultado_kruskal["edges"]),
        "common_edges": aristas_comunes,
        "weighted_common_edges": aristas_comunes_ponderadas,
        "prim_cost": resultado_prim["total_cost"],
        "kruskal_cost": resultado_kruskal["total_cost"],
        "same_cost": comprobacion["same_cost"],
        "same_edges": comprobacion["same_edges"],
        "message": (
            "Comparación final: Prim y Kruskal han construido el mismo "
            f"árbol único con {len(aristas_comunes)} aristas y coste "
            f"{resultado_prim['total_cost']}."
        ),
    }
```

Este estado contiene:

- aristas de Prim;
- aristas de Kruskal;
- aristas comunes;
- pesos de las aristas comunes;
- coste de ambos algoritmos;
- comprobación de igualdad.

#### Resultado final

Los dos algoritmos obtienen:

| Arista | Peso |
|---|---:|
| E—F | 1 |
| B—C | 2 |
| F—G | 3 |
| A—C | 4 |
| H—I | 5 |
| C—D | 6 |
| G—I | 7 |
| B—E | 8 |
| I—J | 9 |

Número de vértices:

```text
10
```

Número de aristas del árbol:

```text
10 - 1 = 9
```

Coste total:

```text
1 + 2 + 3 + 4 + 5 + 6 + 7 + 8 + 9 = 45
```

> **Idea clave:**  
> Prim construye un árbol conectado desde `A`, mientras que Kruskal fusiona componentes independientes. Las estrategias son diferentes, pero ambas obtienen el mismo árbol de expansión mínima único.

---

### 3.6.30. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `06_arbol_expansion_minima_prim_kruskal.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.png)

![Comparación final de Prim y Kruskal](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.png)

La imagen presenta la comparación final entre ambos algoritmos.

A la izquierda aparecen dos tarjetas resumen:

```text
Prim    → 9 aristas, coste 45
Kruskal → 9 aristas, coste 45
```

En el grafo:

- las aristas grises pertenecen al grafo original, pero no al MST;
- las aristas verdes forman el árbol de expansión mínima;
- todos los vértices aparecen conectados;
- no existe ningún ciclo en las aristas verdes.

Debajo del grafo se muestran las nueve aristas del árbol ordenadas por peso:

```text
E—F, B—C, F—G, A—C, H—I, C—D, G—I, B—E, I—J
```

El resumen confirma:

```text
Mismo coste: sí
Mismas aristas: sí
Vértices: 10
Aristas del MST: 9
```

La imagen permite observar que el MST conserva solo nueve de las veinte conexiones originales. Las once aristas restantes son redundantes para mantener la conectividad y aumentarían el coste total.

> **Interpretación:**  
> Prim y Kruskal siguen procesos distintos, pero los pesos únicos obligan a que ambos terminen en el mismo árbol mínimo de coste `45`.

---

### 3.6.31. Vídeo o demostración visual

[06_arbol_expansion_minima_prim_kruskal.webm](https://github.com/user-attachments/assets/2ab1dcd7-7bc7-4cbd-a60e-a9e8e0181558)

El vídeo muestra la animación completa desde el inicio de Prim hasta la comparación final con Kruskal.

#### Primera fase: Prim

Durante la fase de Prim se observa:

1. la selección de `A` como vértice inicial;
2. la incorporación de las primeras aristas a la frontera;
3. la asignación de claves y padres;
4. la evolución de la cola de prioridad;
5. la extracción de la conexión más barata;
6. la incorporación de un nuevo vértice;
7. la selección progresiva de aristas;
8. la actualización de claves;
9. el descarte de entradas obsoletas cuando corresponda;
10. el crecimiento de un único árbol conectado;
11. la actualización del coste acumulado;
12. la finalización al incluir los diez vértices.

Las tarjetas de Prim muestran:

```text
clave = peso de la mejor conexión conocida
padre = vértice que proporciona esa conexión
```

El panel inferior representa la frontera ordenada por peso.

#### Segunda fase: Kruskal

Durante la fase de Kruskal se observa:

1. una componente independiente por vértice;
2. la lista de aristas ordenadas;
3. el examen de la arista de menor peso;
4. la consulta de los representantes con `find`;
5. la aceptación de una arista entre componentes diferentes;
6. la fusión de componentes mediante `union`;
7. el cambio de las etiquetas de componente;
8. el rechazo de una arista si formase un ciclo;
9. la evolución del bosque;
10. la formación de una única componente;
11. la parada al seleccionar nueve aristas.

El panel inferior permite reconocer:

```text
aristas pendientes
arista actual
aristas aceptadas
aristas rechazadas
```

#### Tercera fase: comparación

La animación termina mostrando simultáneamente:

```text
Prim:    9 aristas y coste 45
Kruskal: 9 aristas y coste 45
```

Las aristas comunes se resaltan como árbol de expansión mínima y aparecen ordenadas en la zona inferior.

La comparación visual resume la diferencia fundamental:

```text
Prim
→ hace crecer un árbol conectado desde un vértice inicial

Kruskal
→ construye un bosque y fusiona componentes
```

Aunque el orden de selección es diferente, ambos producen:

```text
E—F
B—C
F—G
A—C
H—I
C—D
G—I
B—E
I—J
```

con coste total:

```text
45
```

> **Idea visual principal:**  
> Prim toma decisiones desde la frontera del árbol actual. Kruskal toma decisiones globales sobre las aristas ordenadas. Ambos conservan la conectividad, evitan ciclos y terminan con `|V| - 1` aristas.

---

### 3.6.32. Complejidad de Prim

La complejidad depende de la representación.

#### Matriz de adyacencia

Buscar el siguiente vértice mínimo puede requerir recorrer todos los vértices.

Complejidad:

```text
O(V²)
```

Puede ser adecuada para grafos densos.

#### Lista de adyacencia y montículo binario

Las aristas se insertan y extraen de una cola de prioridad.

Complejidad habitual:

```text
O(E log V)
```

También puede expresarse como:

```text
O(E log E)
```

en una implementación basada directamente en aristas.

#### Montículo de Fibonacci

Complejidad teórica:

```text
O(E + V log V)
```

aunque su implementación es más compleja y no siempre resulta ventajosa en la práctica.

---

### 3.6.33. Complejidad de Kruskal

La operación dominante suele ser ordenar las aristas:

```text
O(E log E)
```

Como:

```text
E ≤ V²
```

también puede relacionarse con:

```text
O(E log V)
```

Las operaciones de Union-Find tienen coste amortizado:

```text
O(α(V))
```

por operación con compresión de caminos y unión por rango.

Por tanto, la ordenación domina el coste total.

Memoria aproximada:

```text
O(V + E)
```

contando la lista de aristas y Union-Find.

---

### 3.6.34. Grafos no conexos y bosque de expansión mínima

Si el grafo no es conexo, no existe un árbol que abarque todos los vértices.

Ejemplo:

```text
A — B — C

D — E

F
```

Hay tres componentes.

El resultado apropiado es un **bosque de expansión mínima**.

Cada componente conexa recibe su propio árbol mínimo.

Kruskal produce este bosque de forma natural si procesa todas las aristas.

Prim debe ejecutarse nuevamente desde un vértice no visitado de cada componente.

Número de árboles del bosque:

```text
número de componentes conexas
```

Número total de aristas:

```text
|V| - número de componentes
```

---

### 3.6.35. Pesos negativos, cero y repetidos

A diferencia de Dijkstra, Prim y Kruskal pueden trabajar con pesos negativos.

Una arista negativa es especialmente atractiva porque reduce el coste total.

Ejemplo:

```text
A —(-3)— B
```

No existe el problema de recorrer un ciclo negativo repetidamente, porque un árbol no contiene ciclos.

#### Pesos iguales a cero

También son válidos.

#### Pesos repetidos

Pueden generar varios MST.

#### Bucles

Una arista:

```text
A — A
```

no sirve para conectar vértices distintos y debe ignorarse.

#### Aristas paralelas

Si existen varias conexiones entre los mismos extremos, puede seleccionarse la de menor coste, siempre respetando la estructura del grafo.

---

### 3.6.36. Correctitud intuitiva de Prim

Prim mantiene un conjunto conectado:

```text
S
```

En cada paso selecciona la arista más barata que cruza el corte:

```text
(S, V - S)
```

Por la propiedad del corte, esa arista es segura.

Al añadirla:

- el árbol sigue siendo conexo;
- no aparece un ciclo porque el nuevo extremo estaba fuera;
- la solución parcial puede ampliarse hasta un MST.

Tras incorporar todos los vértices, se obtiene un árbol de expansión mínima.

---

### 3.6.37. Correctitud intuitiva de Kruskal

Kruskal mantiene un bosque.

Cada componente del bosque forma parte de alguna posible solución mínima.

Cuando examina una arista:

```text
u — v
```

si `u` y `v` pertenecen a componentes diferentes, la arista más barata disponible que las conecta es segura por la propiedad del corte.

Si ya pertenecen a la misma componente, añadirla formaría un ciclo.

La arista se rechaza.

Al terminar, todas las componentes se han fusionado y el bosque se convierte en un MST.

---

### 3.6.38. Errores comunes

| Error | Consecuencia |
|---|---|
| Confundir MST con camino mínimo | Se interpreta incorrectamente el objetivo |
| Sumar distancias desde un origen en Prim | Se implementa algo parecido a Dijkstra |
| Añadir la arista global más barata en Prim | Puede no pertenecer a la frontera |
| No descartar aristas obsoletas en Prim | Se pueden formar ciclos |
| No ordenar las aristas en Kruskal | Se pierde la estrategia voraz |
| No utilizar una estructura de componentes | La detección de ciclos es ineficiente |
| Añadir una arista entre vértices ya conectados | Se forma un ciclo |
| Detenerse antes de `V - 1` aristas | El resultado puede quedar desconectado |
| Añadir más de `V - 1` aristas | El resultado contiene ciclos |
| Suponer que el MST siempre es único | Los empates pueden producir varias soluciones |
| Rechazar pesos negativos | Los MST sí admiten pesos negativos |
| Ejecutar Prim una sola vez en un grafo no conexo | Solo se cubre una componente |
| Confundir coste total de red con distancias internas | El MST no minimiza cada ruta |
| Usar un grafo dirigido sin adaptación | El problema clásico no se aplica directamente |
| Ignorar bucles | Pueden introducirse aristas inútiles |
| No verificar la conectividad | Puede afirmarse erróneamente que existe un árbol global |

---

### 3.6.39. Relación con navegación y mapas

Un grafo de navegación puede contener muchas conexiones redundantes.

Un MST puede reducirlo a una estructura básica conectada.

Sin embargo, eliminar todas las aristas adicionales puede ser una mala decisión para navegación real.

Una red con forma de árbol:

- no tiene rutas alternativas;
- es vulnerable a la eliminación de una arista;
- puede producir trayectos largos;
- puede concentrar tráfico;
- carece de redundancia.

Por tanto, un MST puede servir como:

- estructura inicial;
- esqueleto de conectividad;
- referencia de coste mínimo;
- herramienta de reducción;
- base para añadir después enlaces redundantes.

No siempre debe utilizarse como red final.

---

### 3.6.40. Relación con Graph SLAM

Un grafo de poses de SLAM contiene:

- vértices que representan poses;
- aristas que representan restricciones;
- ciclos que aportan información de cierre.

Eliminar todas las aristas hasta dejar un árbol reduciría el coste estructural, pero también eliminaría restricciones redundantes importantes para la optimización.

Especialmente, los cierres de bucle son fundamentales para corregir deriva.

Por eso un MST no sustituye al grafo completo de SLAM.

Puede utilizarse como:

- estructura de inicialización;
- esqueleto para recorrer el grafo;
- aproximación para ciertos cálculos;
- herramienta auxiliar para seleccionar una base conectada.

> En navegación se busca una red útil para desplazarse.  
> En Graph SLAM se busca una red de restricciones útil para estimar poses.  
> En un MST se busca minimizar el coste total de conexión.

---

### 3.6.41. Resumen del apartado

Ideas principales:

- Un árbol de expansión contiene todos los vértices.
- Debe ser conexo y no contener ciclos.
- Tiene exactamente `|V| - 1` aristas.
- Un MST minimiza la suma de pesos.
- No minimiza necesariamente las rutas entre cada par.
- El problema clásico utiliza grafos no dirigidos y conexos.
- Puede haber varios MST con el mismo coste.
- Con pesos distintos, el MST es único.
- La propiedad del corte identifica aristas seguras.
- La propiedad del ciclo permite descartar aristas pesadas.
- Prim hace crecer un único árbol.
- Prim selecciona la arista de frontera más barata.
- Prim puede utilizar una cola de prioridad.
- La prioridad de Prim no es una distancia acumulada.
- Kruskal ordena globalmente las aristas.
- Kruskal mantiene un bosque de componentes.
- Union-Find detecta si una arista formaría un ciclo.
- Prim y Kruskal obtienen el mismo coste mínimo.
- En un grafo no conexo se obtiene un bosque mínimo.
- Los pesos negativos y cero son válidos.
- Los empates pueden producir soluciones diferentes.
- El MST se aplica al diseño de redes.
- En robótica puede ayudar a conectar sensores, estaciones o robots.
- Un MST no debe confundirse con una red de navegación robusta.
- Un árbol no sustituye las restricciones redundantes de Graph SLAM.

---

### 3.6.42. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, pesos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Trabaja principalmente con grafos no dirigidos y ponderados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce árboles, ciclos y conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Prim puede usar adyacencias y Kruskal una lista de aristas |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Permite comparar distancias acumuladas con coste global de red |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* busca un destino; Prim conecta todos los vértices |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | Contrasta caminos mínimos con expansión mínima |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas) | Union-Find es la estructura principal de Kruskal |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | Un MST puede actuar como esqueleto de conectividad |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Permite comparar coste de infraestructura y coste de trayectoria |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Un MST puede ser auxiliar, pero no sustituye cierres de bucle |

---

### 3.6.43. Siguiente lectura recomendada

Después de estudiar Prim y Kruskal, la lectura más directa es:

1. [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas)  
   Para profundizar en la estructura que utiliza Kruskal.

2. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar estructuras acíclicas dirigidas.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para analizar cuándo una red mínima es suficiente y cuándo se necesita redundancia.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam)  
   Para distinguir un árbol de conexión de un grafo de restricciones redundantes.

> **Idea de continuidad:**  
> Kruskal necesita saber qué vértices pertenecen a la misma componente. El siguiente apartado estudiará Union-Find y los algoritmos para identificar componentes conectadas.

---

<a id="3-7-union-find-y-componentes-conectadas"></a>

## 3.7. Union-Find y componentes conectadas

Una **componente conectada** es un conjunto máximo de vértices de un grafo no dirigido en el que cualquier vértice puede alcanzar a cualquier otro mediante algún camino.

Si un grafo contiene varias componentes, no existe ningún camino entre vértices que pertenezcan a componentes diferentes.

Ejemplo:

```text
A — B — C

D — E

F
```

Este grafo tiene tres componentes conectadas:

```text
{A, B, C}
{D, E}
{F}
```

La estructura **Union-Find**, también llamada **Disjoint Set Union** o **DSU**, permite mantener conjuntos disjuntos y responder de forma eficiente a preguntas como:

```text
¿Pertenecen dos vértices a la misma componente?
¿Qué ocurre al añadir una nueva arista?
¿La nueva arista une dos componentes?
¿La nueva arista forma un ciclo?
```

Union-Find es especialmente importante en el algoritmo de Kruskal, pero también aparece en problemas de conectividad dinámica, agrupación, fusión de mapas y coordinación entre robots.

> **Idea principal:**  
> Las componentes conectadas describen qué partes de un grafo están comunicadas. Union-Find permite mantener y fusionar esas partes de forma muy eficiente cuando se añaden conexiones.

---

### 3.7.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC37["3.7. Union-Find y componentes conectadas"]

    SEC3 --> SEC37

    SEC37 --> CC["Componentes conectadas"]
    SEC37 --> SEARCH["Detección con BFS y DFS"]
    SEC37 --> UF["Estructura Union-Find"]
    SEC37 --> FIND["Operación find"]
    SEC37 --> UNION["Operación union"]
    SEC37 --> OPT["Optimizaciones"]
    SEC37 --> CYCLE["Detección de ciclos"]
    SEC37 --> DYN["Conectividad dinámica"]
    SEC37 --> ROB["Aplicaciones en robótica"]
    SEC37 --> CODE["Código, imagen y vídeo"]

    OPT --> PC["Compresión de caminos"]
    OPT --> RANK["Unión por rango o tamaño"]
    CYCLE --> KRUSKAL["Relación con Kruskal"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC37 section;
    class CC,SEARCH,UF,FIND,UNION,OPT,CYCLE,DYN,ROB,CODE,PC,RANK,KRUSKAL item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC37 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas" "Ir a 3.7. Union-Find y componentes conectadas"
    click CC "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#374-qué-es-una-componente-conectada" "Ir a componentes conectadas"
    click SEARCH "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#379-componentes-mediante-bfs-o-dfs" "Ir a detección con BFS o DFS"
    click UF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3713-estructura-union-find" "Ir a Union-Find"
    click FIND "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3716-operación-find" "Ir a find"
    click UNION "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3717-operación-union" "Ir a union"
    click OPT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3719-optimizaciones-de-union-find" "Ir a las optimizaciones"
    click CYCLE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3724-detección-de-ciclos-con-union-find" "Ir a detección de ciclos"
    click DYN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3728-conectividad-dinámica" "Ir a conectividad dinámica"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3732-aplicaciones-en-robótica" "Ir a aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3735-código-del-apartado" "Ir al código"
```

---

### 3.7.2. Objetivo del apartado

El objetivo de este apartado es comprender cómo se identifican las componentes conectadas y cómo Union-Find permite mantenerlas cuando se añaden aristas.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué es una componente conectada?
- ¿Qué significa que una componente sea máxima?
- ¿Qué diferencia existe entre un grafo conexo y uno no conexo?
- ¿Qué es un vértice aislado?
- ¿Cómo se calculan las componentes con BFS o DFS?
- ¿Qué diferencia existe entre componentes débiles y fuertes en grafos dirigidos?
- ¿Qué representa un conjunto disjunto?
- ¿Qué almacena el vector `parent`?
- ¿Qué devuelve la operación `find`?
- ¿Qué hace la operación `union`?
- ¿Cómo se detecta que dos vértices ya están conectados?
- ¿Cómo se determina si una arista formará un ciclo?
- ¿Qué es la compresión de caminos?
- ¿Qué es la unión por rango o por tamaño?
- ¿Por qué Union-Find es casi constante en la práctica?
- ¿Qué relación tiene con Kruskal?
- ¿Qué tipo de conectividad dinámica puede resolver?
- ¿Por qué eliminar aristas es más difícil?
- ¿Cómo puede aplicarse a mapas separados, fusión de grafos y multi-robot SLAM?

---

### 3.7.3. Motivación: identificar regiones separadas

Supongamos que un robot dispone de un mapa topológico con varias zonas.

```text
Zona 1:
Entrada — Pasillo — Cocina

Zona 2:
Garaje — Almacén

Zona 3:
Exterior
```

Si no existe ninguna conexión entre las zonas, el robot no puede desplazarse de una a otra.

Antes de planificar una ruta conviene responder:

```text
¿El origen y el destino pertenecen a la misma componente?
```

Si la respuesta es no, ningún algoritmo de caminos mínimos encontrará una ruta.

Las componentes conectadas también permiten detectar:

- mapas fragmentados;
- grupos de sensores aislados;
- robots sin comunicación con el resto;
- regiones separadas por obstáculos;
- subgrafos independientes;
- partes de un mapa todavía no fusionadas.

---

### 3.7.4. Qué es una componente conectada

Sea un grafo no dirigido:

```text
G = (V, E)
```

Una componente conectada es un subconjunto de vértices:

```text
C ⊆ V
```

tal que:

1. existe un camino entre cualquier par de vértices de `C`;
2. no puede añadirse ningún otro vértice de `V` manteniendo esa propiedad.

La segunda condición significa que la componente es **máxima**.

Ejemplo:

```text
A — B — C — D
```

El conjunto:

```text
{A, B, C}
```

es conectado, pero no es una componente máxima porque puede añadirse `D`.

La componente completa es:

```text
{A, B, C, D}
```

---

### 3.7.5. Grafo conexo y grafo no conexo

Un grafo es **conexo** si tiene una sola componente conectada.

```text
A — B
|   |
C — D
```

Todos los vértices pueden alcanzarse entre sí.

Un grafo es **no conexo** si tiene dos o más componentes.

```text
A — B — C

D — E

F
```

En este caso:

```text
número de componentes = 3
```

Un grafo no dirigido con `n` vértices puede tener entre:

```text
1 y n
```

componentes.

- una componente si es conexo;
- `n` componentes si todos los vértices están aislados.

---

### 3.7.6. Vértices aislados

Un vértice aislado tiene grado cero:

```text
grado(v) = 0
```

No está conectado mediante ninguna arista.

Ejemplo:

```text
A — B

C
```

Las componentes son:

```text
{A, B}
{C}
```

Por tanto, un vértice aislado constituye por sí mismo una componente conectada.

Esto es importante al implementar algoritmos: no deben ignorarse los vértices que no aparecen en ninguna arista.

---

### 3.7.7. Partición del conjunto de vértices

Las componentes conectadas forman una partición de `V`.

Esto significa que:

- cada vértice pertenece a una única componente;
- las componentes no se solapan;
- la unión de todas las componentes es `V`.

Formalmente:

```text
C₁ ∪ C₂ ∪ ... ∪ Cₖ = V
```

y para componentes diferentes:

```text
Cᵢ ∩ Cⱼ = ∅
```

Esta idea conecta directamente con Union-Find, que mantiene una colección de conjuntos disjuntos.

---

### 3.7.8. Relación de equivalencia

En un grafo no dirigido puede definirse la relación:

```text
u ~ v
```

si existe un camino entre `u` y `v`.

Esta relación es:

#### Reflexiva

Todo vértice está conectado consigo mismo mediante un camino de longitud cero.

```text
u ~ u
```

#### Simétrica

Si existe un camino de `u` a `v`, también puede recorrerse en sentido contrario.

```text
u ~ v  ⇒  v ~ u
```

#### Transitiva

Si `u` está conectado con `v` y `v` con `w`, entonces `u` está conectado con `w`.

```text
u ~ v y v ~ w  ⇒  u ~ w
```

Por tanto, la conectividad define clases de equivalencia. Cada clase es una componente conectada.

---

### 3.7.9. Componentes mediante BFS o DFS

Las componentes de un grafo estático pueden calcularse mediante BFS o DFS.

Procedimiento:

1. marcar todos los vértices como no visitados;
2. elegir un vértice no visitado;
3. ejecutar BFS o DFS desde él;
4. todos los vértices alcanzados forman una componente;
5. repetir desde otro vértice no visitado;
6. terminar cuando todos hayan sido visitados.

Pseudocódigo:

```text
COMPONENTES(grafo):

    visitados = conjunto vacío
    componentes = lista vacía

    para cada vértice v:

        si v no está visitado:

            componente = BFS_o_DFS(v)
            añadir componente
            marcar sus vértices como visitados

    devolver componentes
```

Complejidad:

```text
O(V + E)
```

porque cada vértice y cada arista se procesan un número constante de veces.

---

### 3.7.10. Ejemplo de componentes con DFS

Consideremos:

```text
A — B — C

D — E
|   |
F — G

H
```

#### Primera DFS desde A

Visita:

```text
A, B, C
```

Primera componente:

```text
{A, B, C}
```

#### Siguiente vértice no visitado: D

Visita:

```text
D, E, F, G
```

Segunda componente:

```text
{D, E, F, G}
```

#### Siguiente vértice no visitado: H

Visita:

```text
H
```

Tercera componente:

```text
{H}
```

Resultado:

```text
3 componentes
```

---

### 3.7.11. Componentes en grafos dirigidos

En grafos dirigidos la conectividad requiere una distinción adicional.

#### Componente débilmente conectada

Se ignora temporalmente la dirección de las aristas.

Si el subgrafo resultante es conexo, los vértices pertenecen a la misma componente débil.

Ejemplo:

```text
A → B ← C
```

Ignorando las flechas:

```text
A — B — C
```

Los tres vértices forman una componente débil.

#### Componente fuertemente conectada

Para cualquier par `u`, `v` deben existir caminos dirigidos:

```text
u → ... → v
v → ... → u
```

Ejemplo:

```text
A → B → C
↑       ↓
└───────┘
```

Los tres vértices forman una componente fuertemente conectada.

Union-Find clásico representa conectividad no dirigida. No calcula componentes fuertemente conectadas.

---

### 3.7.12. Cuándo usar BFS/DFS y cuándo Union-Find

| Situación | Método apropiado |
|---|---|
| Grafo estático completo | BFS o DFS |
| Calcular todas las componentes una vez | BFS o DFS |
| Añadir aristas progresivamente | Union-Find |
| Muchas consultas `¿u y v están conectados?` | Union-Find |
| Detectar ciclos al añadir aristas | Union-Find |
| Componentes fuertemente conectadas | Tarjan o Kosaraju |
| Eliminar aristas dinámicamente | Union-Find clásico no es suficiente |
| Recorrer los vértices de cada componente | BFS, DFS o agrupación posterior |

BFS y DFS exploran explícitamente el grafo.

Union-Find mantiene una representación compacta de la partición en componentes.

---

### 3.7.13. Estructura Union-Find

Union-Find mantiene varios conjuntos que no se solapan.

Estado inicial para:

```text
A, B, C, D, E
```

```text
{A} {B} {C} {D} {E}
```

Cada elemento comienza en su propio conjunto.

Al procesar conexiones:

```text
union(A, B)
union(C, D)
union(B, C)
```

las componentes evolucionan:

```text
{A, B} {C} {D} {E}
{A, B} {C, D} {E}
{A, B, C, D} {E}
```

Union-Find no necesita almacenar todos los caminos del grafo. Solo necesita saber qué elementos comparten representante.

---

### 3.7.14. Representación mediante árboles

Cada conjunto se representa internamente mediante un árbol.

Ejemplo:

```text
A
├── B
└── C
    └── D
```

El vértice raíz actúa como representante.

Puede almacenarse mediante un diccionario o vector:

```text
parent[A] = A
parent[B] = A
parent[C] = A
parent[D] = C
```

Un elemento es raíz cuando:

```text
parent[x] = x
```

Los árboles de Union-Find son estructuras internas. No son necesariamente subgrafos del grafo original.

---

### 3.7.15. Representante de una componente

Cada componente tiene un representante.

Ejemplo:

```text
Componente = {A, B, C, D}
Representante = A
```

El representante no tiene por qué poseer un significado especial en el problema.

Sirve como etiqueta interna para comparar componentes.

Dos vértices están conectados si:

```text
find(u) = find(v)
```

El representante puede cambiar después de una unión.

Por eso no debe asumirse que siempre será el menor vértice, salvo que la implementación lo garantice explícitamente.

---

### 3.7.16. Operación `find`

La operación:

```text
find(x)
```

recorre los enlaces `parent` hasta llegar a la raíz.

Pseudocódigo básico:

```text
FIND(x):

    mientras parent[x] != x:
        x = parent[x]

    devolver x
```

Ejemplo:

```text
parent[D] = C
parent[C] = A
parent[A] = A
```

Entonces:

```text
find(D) = A
```

porque el recorrido es:

```text
D → C → A
```

---

### 3.7.17. Operación `union`

La operación:

```text
union(x, y)
```

fusiona las componentes de `x` e `y`.

Proceso:

1. calcular `raíz_x = find(x)`;
2. calcular `raíz_y = find(y)`;
3. si son iguales, ya pertenecen al mismo conjunto;
4. si son diferentes, conectar una raíz bajo la otra.

Pseudocódigo básico:

```text
UNION(x, y):

    raíz_x = FIND(x)
    raíz_y = FIND(y)

    si raíz_x == raíz_y:
        devolver falso

    parent[raíz_y] = raíz_x
    devolver verdadero
```

El valor devuelto puede indicar si realmente se produjo una fusión.

---

### 3.7.18. Consulta de conectividad

Para saber si dos vértices pertenecen a la misma componente:

```text
conectados(u, v) =
    find(u) == find(v)
```

Ejemplo:

```text
find(A) = A
find(C) = A
find(E) = E
```

Entonces:

```text
A y C están conectados
A y E no están conectados
```

Esta consulta es la base de:

- detección de ciclos;
- Kruskal;
- fusión de componentes;
- validación de conectividad;
- consultas dinámicas.

---

### 3.7.19. Optimizaciones de Union-Find

Una implementación básica puede crear árboles muy altos.

Ejemplo desfavorable:

```text
A ← B ← C ← D ← E ← F
```

La consulta:

```text
find(F)
```

debe recorrer muchos enlaces.

Las dos optimizaciones clásicas son:

1. compresión de caminos;
2. unión por rango o tamaño.

Juntas hacen que las operaciones sean extremadamente eficientes.

---

### 3.7.20. Compresión de caminos

La compresión de caminos modifica `find`.

Después de localizar la raíz, todos los elementos visitados pasan a apuntar directamente a ella.

Antes:

```text
F → E → D → C → A
```

Después de:

```text
find(F)
```

puede quedar:

```text
F → A
E → A
D → A
C → A
```

Pseudocódigo recursivo:

```text
FIND(x):

    si parent[x] != x:
        parent[x] = FIND(parent[x])

    devolver parent[x]
```

La consulta no solo devuelve el representante: también acelera consultas futuras.

---

### 3.7.21. Unión por rango

El rango aproxima la altura del árbol.

Al fusionar dos componentes, la raíz de menor rango se coloca debajo de la de mayor rango.

```text
si rank[raíz_x] < rank[raíz_y]:
    parent[raíz_x] = raíz_y

si rank[raíz_x] > rank[raíz_y]:
    parent[raíz_y] = raíz_x

si son iguales:
    parent[raíz_y] = raíz_x
    rank[raíz_x] += 1
```

Esta técnica evita que los árboles crezcan innecesariamente.

El rango no siempre coincide con la altura real después de aplicar compresión de caminos.

---

### 3.7.22. Unión por tamaño

Una alternativa al rango consiste en almacenar:

```text
size[raíz] = número de elementos
```

Al unir:

```text
componente pequeña → debajo de componente grande
```

Pseudocódigo:

```text
si size[raíz_x] < size[raíz_y]:
    intercambiar raíces

parent[raíz_y] = raíz_x
size[raíz_x] += size[raíz_y]
```

Unión por rango y unión por tamaño cumplen un objetivo similar.

Normalmente se elige una de las dos, no ambas simultáneamente.

---

### 3.7.23. Complejidad de Union-Find

Con compresión de caminos y unión por rango o tamaño, una secuencia de operaciones tiene coste amortizado:

```text
O(α(V))
```

donde `α` es la función inversa de Ackermann.

Esta función crece tan lentamente que, para tamaños prácticos, su valor es muy pequeño.

Por ello suele describirse Union-Find como una estructura de coste:

```text
casi constante
```

Inicialización:

```text
O(V)
```

Memoria:

```text
O(V)
```

Cada elemento necesita al menos un padre y, normalmente, rango o tamaño.

---

### 3.7.24. Detección de ciclos con Union-Find

En un grafo no dirigido, una arista:

```text
u — v
```

forma un ciclo si `u` y `v` ya pertenecen a la misma componente antes de añadirla.

Criterio:

```text
si find(u) == find(v):
    la arista forma un ciclo
si no:
    union(u, v)
```

Pseudocódigo:

```text
para cada arista (u, v):

    si FIND(u) == FIND(v):
        ciclo detectado

    si no:
        UNION(u, v)
```

Union-Find detecta el momento en que una nueva arista conecta dos vértices que ya tenían algún camino entre sí.

---

### 3.7.25. Ejemplo de detección de ciclos

Procesamos:

```text
A—B
B—C
C—D
A—D
```

#### Arista `A—B`

```text
find(A) != find(B)
```

Se fusionan:

```text
{A, B}
```

#### Arista `B—C`

```text
find(B) != find(C)
```

Resultado:

```text
{A, B, C}
```

#### Arista `C—D`

Resultado:

```text
{A, B, C, D}
```

#### Arista `A—D`

Ahora:

```text
find(A) == find(D)
```

Ya existe un camino:

```text
A — B — C — D
```

La nueva arista cierra el ciclo:

```text
A — B — C — D — A
```

---

### 3.7.26. Relación con Kruskal

Kruskal procesa las aristas por peso ascendente.

Para cada arista:

```text
(u, v, peso)
```

consulta:

```text
find(u)
find(v)
```

#### Componentes diferentes

```text
find(u) != find(v)
```

La arista:

- no forma un ciclo;
- une dos componentes;
- puede seleccionarse;
- provoca `union(u, v)`.

#### Misma componente

```text
find(u) == find(v)
```

La arista formaría un ciclo y se rechaza.

Por tanto, Union-Find es la estructura que permite a Kruskal mantener eficientemente el bosque de componentes.

---

### 3.7.27. Componentes finales a partir de Union-Find

Después de procesar todas las aristas, puede obtenerse la componente de cada vértice mediante:

```text
find(v)
```

Ejemplo:

| Vértice | Representante |
|---|---|
| A | A |
| B | A |
| C | A |
| D | D |
| E | D |
| F | F |

Agrupando por representante:

```text
A → {A, B, C}
D → {D, E}
F → {F}
```

Para producir una salida estable puede utilizarse una etiqueta canónica, por ejemplo el menor vértice de cada componente.

La estructura interna puede tener otra raíz, pero la presentación puede utilizar una etiqueta legible.

---

### 3.7.28. Conectividad dinámica

Un problema de conectividad dinámica recibe operaciones a lo largo del tiempo.

Ejemplo:

```text
añadir A—B
consultar A y C
añadir B—C
consultar A y C
```

Union-Find responde:

```text
tras A—B:
A y C no están conectados

tras B—C:
A y C sí están conectados
```

Este modelo se denomina a veces conectividad dinámica incremental porque solo se añaden aristas.

Union-Find puede procesar grandes secuencias de:

```text
union
find
connected
```

de forma muy eficiente.

---

### 3.7.29. Limitación: eliminar aristas

Union-Find clásico maneja bien:

```text
añadir conexiones
fusionar componentes
```

pero no maneja directamente:

```text
eliminar una arista
dividir una componente
```

Supongamos:

```text
A — B — C
```

Después de fusionar los tres vértices, se elimina:

```text
B — C
```

La estructura Union-Find no conserva suficiente información para saber automáticamente que `C` debe separarse.

Para problemas con inserciones y eliminaciones pueden utilizarse:

- reconstrucción periódica;
- procesamiento offline;
- segment trees temporales con rollback;
- árboles dinámicos;
- algoritmos específicos de conectividad dinámica.

---

### 3.7.30. Procesamiento offline y rollback

Algunos problemas conocen todas las consultas por adelantado.

En ese caso pueden reorganizarse temporalmente y procesarse de forma offline.

Una variante denominada **Union-Find con rollback** permite deshacer uniones.

En lugar de aplicar compresión de caminos, guarda cambios en una pila:

```text
union
union
rollback
union
```

Esto resulta útil en:

- consultas temporales;
- divide y vencerás;
- segmentos de tiempo;
- conectividad con aristas activas durante intervalos.

Esta variante es más avanzada y no sustituye al Union-Find clásico en problemas sencillos.

---

### 3.7.31. Componentes en mapas y navegación

Un mapa de ocupación puede generar varias regiones libres separadas.

Ejemplo:

```text
████████████
█ S   █    █
█     █    █
███████    █
█        G █
████████████
```

Si una pared divide completamente el espacio, las celdas libres pueden pertenecer a componentes diferentes.

Antes de ejecutar A* o Dijkstra puede comprobarse:

```text
componente(inicio) == componente(objetivo)
```

Si son distintas:

- no existe camino;
- el planificador puede terminar inmediatamente;
- debe abrirse una conexión o cambiar el mapa.

En grids estáticos suele utilizarse BFS/DFS para etiquetar regiones. Union-Find es útil cuando las celdas o conexiones se habilitan progresivamente.

---

### 3.7.32. Aplicaciones en robótica

Union-Find y las componentes conectadas aparecen en varios problemas robóticos.

#### Mapas separados

Detectar regiones que todavía no están conectadas en un mapa topológico.

#### Fusión de grafos

Cuando dos subgrafos comparten una correspondencia fiable, pueden fusionarse sus componentes.

#### Redes multi-robot

Determinar qué robots pueden comunicarse entre sí.

```text
Robot A ↔ Robot B
Robot B ↔ Robot C
Robot D aislado
```

Componentes:

```text
{A, B, C}
{D}
```

#### Sensores y balizas

Comprobar qué sensores pertenecen a una misma red de comunicación.

#### Exploración

Agrupar regiones alcanzables y separar fronteras que pertenecen a espacios distintos.

#### Planificación

Evitar ejecutar un algoritmo de caminos mínimos entre regiones desconectadas.

#### Procesamiento de nubes de puntos

Agrupar elementos conectados según una relación de proximidad.

#### Segmentación

Fusionar regiones vecinas que cumplen un criterio común.

---

### 3.7.33. Unión de mapas y multi-robot SLAM

En multi-robot SLAM, cada robot puede construir inicialmente su propio grafo.

```text
Grafo del robot 1
Grafo del robot 2
Grafo del robot 3
```

Mientras no exista una observación común, los grafos pueden considerarse componentes independientes.

Cuando se detecta una correspondencia entre robots:

```text
landmark compartido
cierre de bucle inter-robot
pose relativa entre mapas
```

puede establecerse una conexión entre componentes.

Union-Find puede utilizarse para mantener una visión de alto nivel:

```text
¿Qué mapas ya están relacionados?
¿Qué robots pertenecen al mismo grupo de estimación?
¿Esta nueva correspondencia une dos mapas separados?
¿La observación crea una restricción redundante dentro de un grupo ya unido?
```

Sin embargo, Union-Find no calcula las transformaciones geométricas ni optimiza las poses.

Solo mantiene información de conectividad.

---

### 3.7.34. Union-Find no sustituye a la optimización de grafos

En Graph SLAM, una nueva arista puede representar una restricción geométrica:

```text
zᵢⱼ ≈ xᵢ⁻¹xⱼ
```

Union-Find puede indicar si las poses `i` y `j` ya pertenecen a la misma componente.

Pero no calcula:

- error residual;
- jacobianos;
- matrices de información;
- correcciones de pose;
- optimización no lineal;
- consistencia geométrica.

Por tanto:

```text
Union-Find
→ conectividad discreta

Optimización de grafos
→ estimación geométrica continua
```

Ambas herramientas pueden colaborar, pero resuelven problemas diferentes.

---

### 3.7.35. Código del apartado

`07_union_find_componentes.py`: se hará más adelante cuando se cree el código del apartado.

La idea prevista para el script será:

- crear un grafo no dirigido con varias componentes;
- incluir una componente grande;
- incluir una segunda componente más pequeña;
- incluir uno o varios vértices aislados;
- calcular componentes mediante BFS o DFS;
- implementar una clase `UnionFind`;
- inicializar un conjunto por vértice;
- procesar las aristas progresivamente;
- ejecutar `find` y `union`;
- aplicar compresión de caminos;
- aplicar unión por rango o tamaño;
- detectar cuándo una arista une componentes;
- detectar cuándo una arista forma un ciclo;
- agrupar los vértices por representante;
- comparar las componentes con NetworkX;
- registrar los estados necesarios para la animación;
- colorear visualmente cada componente.

El script se guardará previsiblemente en:

```text
Grafos/03_algoritmos/07_union_find_componentes.py
```

---

### 3.7.36. Resultado visual previsto

`07_union_find_componentes.py`: se hará más adelante cuando se cree el código del apartado.

La imagen final debería mostrar:

- el grafo completo;
- cada componente con un estilo diferente;
- vértices aislados claramente identificados;
- una lista de componentes;
- el representante de cada vértice;
- el número total de componentes;
- las aristas que unieron componentes;
- las aristas que habrían formado ciclos;
- una comparación entre el resultado de BFS/DFS y Union-Find.

Ejemplo de resumen:

| Componente | Vértices | Tamaño |
|---|---|---:|
| C₁ | A, B, C, D | 4 |
| C₂ | E, F, G | 3 |
| C₃ | H | 1 |

También sería útil mostrar:

```text
find(A) = representante de C₁
find(F) = representante de C₂
find(H) = H
```

La figura debería dejar claro que el color representa pertenencia a una componente, no orden de visita ni distancia.

---

### 3.7.37. Vídeo o demostración visual

`07_union_find_componentes.py`: se hará más adelante cuando se cree el código del apartado.

El vídeo es opcional, pero una animación completa podría mostrar:

1. un conjunto independiente por vértice;
2. la lista de aristas que se procesarán;
3. la consulta `find` sobre los extremos;
4. la comparación de representantes;
5. la unión de dos componentes;
6. el cambio de color de los grupos;
7. la actualización de padres;
8. la compresión de caminos;
9. la unión por rango o tamaño;
10. el crecimiento de las componentes;
11. la detección de una arista redundante;
12. la identificación de un ciclo;
13. las componentes finales;
14. la comparación con BFS o DFS.

La animación debería diferenciar:

```text
Arista aceptada
→ une dos componentes

Arista rechazada
→ sus extremos ya estaban conectados
```

---

### 3.7.38. Comparación entre BFS, DFS y Union-Find

| Característica | BFS | DFS | Union-Find |
|---|---|---|---|
| Recorre el grafo | Sí | Sí | No de forma explícita |
| Calcula componentes estáticas | Sí | Sí | Sí al procesar aristas |
| Consulta de conectividad repetida | Requiere búsqueda o etiquetas | Requiere búsqueda o etiquetas | Muy eficiente |
| Añadir aristas | Puede requerir nuevo recorrido | Puede requerir nuevo recorrido | Unión eficiente |
| Eliminar aristas | Recalcular puede ser necesario | Recalcular puede ser necesario | No soportado directamente |
| Devuelve orden de exploración | Sí | Sí | No |
| Detecta ciclos no dirigidos | Sí | Sí | Sí al añadir aristas |
| Componentes fuertes dirigidas | No directamente | Con algoritmos específicos | No |
| Memoria principal | Cola y visitados | Pila y visitados | Padres y rangos/tamaños |

Union-Find no reemplaza BFS o DFS en todos los contextos.

Cada herramienta conserva información diferente.

---

### 3.7.39. Errores comunes

| Error | Consecuencia |
|---|---|
| Ignorar vértices aislados | Se pierde una componente |
| Confundir conjunto conectado con componente máxima | Se devuelven subconjuntos incompletos |
| Usar Union-Find para componentes fuertes | El resultado es incorrecto |
| Comparar `parent[u]` y `parent[v]` sin ejecutar `find` | Pueden parecer distintos aunque compartan raíz |
| Aplicar `union` sin obtener las raíces | Se crean estructuras incorrectas |
| Unir siempre en una dirección | Pueden aparecer árboles altos |
| No aplicar rango o tamaño | Empeora el rendimiento |
| Interpretar el rango como tamaño exacto | Se usa incorrectamente la estructura |
| Suponer que el representante es estable | Puede cambiar después de una unión |
| Suponer que la raíz es el menor elemento | No está garantizado |
| Aplicar compresión de caminos incorrectamente | Se rompen enlaces internos |
| Añadir una arista antes de comprobar sus raíces | Puede ocultarse la detección del ciclo |
| Usar Union-Find para eliminar aristas | La estructura no puede separar componentes |
| Confundir árbol interno con aristas del grafo | `parent` no representa necesariamente conexiones reales |
| No normalizar resultados para mostrarlos | Las etiquetas pueden cambiar entre ejecuciones |
| Ejecutar caminos mínimos entre componentes distintas | Se realiza trabajo innecesario |
| Confundir conectividad con consistencia geométrica | Un grafo conectado puede contener restricciones erróneas |

---

### 3.7.40. Correctitud intuitiva

Union-Find mantiene el siguiente invariante:

```text
dos elementos tienen la misma raíz
si y solo si pertenecen al mismo conjunto
```

Inicialmente, cada elemento es su propia raíz.

```text
find(x) = x
```

Cuando se ejecuta:

```text
union(x, y)
```

se fusionan exactamente las dos componentes que contienen a `x` e `y`.

La compresión de caminos cambia la forma interna, pero no cambia qué elementos pertenecen a cada conjunto.

La unión por rango o tamaño también modifica la estructura interna sin alterar la partición.

Por tanto, las consultas de conectividad permanecen correctas.

---

### 3.7.41. Variantes y extensiones

Union-Find puede ampliarse para almacenar información adicional por componente.

Ejemplos:

- tamaño;
- peso total;
- mínimo o máximo;
- número de aristas;
- etiqueta semántica;
- estado activo;
- suma de valores;
- paridad;
- diferencias relativas.

Algunas variantes permiten mantener relaciones adicionales entre un nodo y su raíz.

Sin embargo, cada ampliación debe preservar correctamente las actualizaciones durante `find` y `union`.

---

### 3.7.42. Resumen del apartado

Ideas principales:

- Una componente conectada es un conjunto máximo de vértices mutuamente alcanzables.
- Un grafo conexo tiene una sola componente.
- Un vértice aislado forma una componente de tamaño uno.
- Las componentes forman una partición del conjunto de vértices.
- BFS y DFS calculan componentes estáticas en `O(V + E)`.
- En grafos dirigidos existen componentes débiles y fuertes.
- Union-Find mantiene conjuntos disjuntos.
- Cada conjunto se representa mediante un árbol interno.
- `find` devuelve el representante.
- `union` fusiona dos componentes.
- Dos vértices están conectados si tienen la misma raíz.
- La compresión de caminos aplana los árboles.
- La unión por rango o tamaño evita árboles profundos.
- El coste amortizado es `O(α(V))`.
- Una arista forma un ciclo si sus extremos ya comparten representante.
- Kruskal utiliza Union-Find para evitar ciclos.
- Union-Find funciona especialmente bien al añadir aristas.
- Union-Find clásico no permite eliminar conexiones de forma directa.
- En mapas puede detectar regiones separadas.
- En multi-robot SLAM puede indicar qué grafos ya están relacionados.
- Union-Find no sustituye a la optimización geométrica.

---

### 3.7.43. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, vecinos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Distingue grafos dirigidos y no dirigidos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce conectividad, componentes y ciclos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Union-Find utiliza vectores o diccionarios de padres |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS puede identificar una componente completa |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | DFS puede recorrer todas las componentes |
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal) | Kruskal utiliza Union-Find |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Permite contrastar conectividad no dirigida con estructura dirigida |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | Las componentes indican regiones alcanzables |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Evita planificar entre estados desconectados |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#61-introducción-a-slam) | Un mapa puede contener regiones todavía no relacionadas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Union-Find puede mantener conectividad entre subgrafos |
| [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#65-slam-multi-robot) | Las correspondencias pueden fusionar componentes de mapas |

---

### 3.7.44. Siguiente lectura recomendada

Después de estudiar Union-Find y componentes conectadas, las siguientes lecturas recomendadas son:

1. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar dependencias dirigidas sin ciclos.

2. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#39-flujo-máximo-y-cortes-mínimos)  
   Para profundizar en cortes y capacidad de conexión.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para aplicar componentes a regiones alcanzables.

4. [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#65-slam-multi-robot)  
   Para analizar la fusión de submapas y grafos de distintos robots.

> **Idea de continuidad:**  
> Union-Find organiza conectividad no dirigida mediante conjuntos disjuntos. El siguiente apartado estudiará grafos dirigidos acíclicos, donde la ausencia de ciclos permite ordenar dependencias.

---

<a id="3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico"></a>

## 3.8. Grafos dirigidos acíclicos y ordenamiento topológico

- **Descripción breve:**  
  Explicar DAGs y cómo ordenar tareas respetando dependencias.

- **Código previsto:**  
  `13_orden_topologico.py`

- **Descripción breve del código:**  
  Crear un grafo de tareas de un robot y calcular un orden válido de ejecución.

- **GUI / resultado visual esperado:**  
  Grafo dirigido de dependencias y lista ordenada de tareas.

- **Vídeo:**  
  Opcional.

- **Imágenes:**  
  Sí, imagen del grafo de tareas.

- **Conexiones recomendadas:**  
  ROS2 Actions, planificación simbólica, automatización.

- **Material pendiente:**  
  - TODO: añadir explicación completa.
  - TODO: añadir enlace al código real del repositorio.
  - TODO: añadir imagen de resultado.
  - TODO: añadir vídeo demostrativo si corresponde.

<a id="3-9-flujo-maximo-y-cortes-minimos"></a>

## 3.9. Flujo máximo y cortes mínimos

- **Descripción breve:**  
  Explicar redes donde importa la capacidad máxima entre una fuente y un sumidero.

- **Código previsto:**  
  `14_flujo_maximo.py`

- **Descripción breve del código:**  
  Crear una red con fuente, sumidero y capacidades en aristas.

- **GUI / resultado visual esperado:**  
  Grafo dirigido con etiquetas `flujo/capacidad` y valor de flujo máximo.

- **Vídeo:**  
  Opcional.

- **Imágenes:**  
  Sí, imagen de red de flujo.

- **Conexiones recomendadas:**  
  Logística, tráfico, comunicación entre robots.

- **Material pendiente:**  
  - TODO: añadir explicación completa.
  - TODO: añadir enlace al cód