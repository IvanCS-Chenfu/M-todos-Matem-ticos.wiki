<a id="inicio-grafos-2"></a>

# Grafos (2)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **3.6** y reúne el temario hasta **4.2**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

## ➡️ Páginas siguientes

- [Ir a Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))
- [Ir a Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))
- [Ir a Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- [Ir a Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- [Ir a Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))


<a id="indice-grafos-2"></a>

## 📑 Índice de esta página

3. [Continuación de Algoritmos fundamentales en grafos](#3-6-arboles-de-expansion-minima-prim-y-kruskal)
   - [3.6. Árboles de expansión mínima: Prim y Kruskal](#3-6-arboles-de-expansion-minima-prim-y-kruskal)
   - [3.7. Union-Find y componentes conectadas](#3-7-union-find-y-componentes-conectadas)
   - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
   - [3.9. Flujo máximo y cortes mínimos](#3-9-flujo-maximo-y-cortes-minimos)
   - [3.10. Centralidad, PageRank y comunidades](#3-10-centralidad-pagerank-y-comunidades)

4. [Grafos aplicados a robótica](#4-grafos-aplicados-a-robotica)
   - [4.1. Por qué los grafos son importantes en robótica](#4-1-por-que-los-grafos-son-importantes-en-robotica)
   - [4.2. Grafos para navegación](#4-2-grafos-para-navegacion)


<a id="3-6-arboles-de-expansion-minima-prim-y-kruskal"></a>

## 3.6. Árboles de expansión mínima: Prim y Kruskal

Un árbol de expansión mínima conecta todos los vértices de un grafo ponderado conexo con coste total mínimo y sin ciclos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.6. Árboles de expansión mínima: Prim y Kruskal"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 3.6.1. Intuición y problema

Kruskal ordena aristas por peso y las añade si no crean ciclo, normalmente con Union-Find. Prim hace crecer un árbol desde un vértice seleccionando la arista más barata que cruza la frontera.

### 3.6.2. Definición y estructura

El MST no busca un camino mínimo entre dos puntos: optimiza el coste total de conectar toda la red. Puede haber varios MST si existen empates.

### 3.6.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 3.6.4. Ejemplo razonado

En diseño de una red de sensores, un MST puede sugerir una estructura de comunicación de coste total bajo; en Graph SLAM puede servir como backbone conceptual o para inicializaciones.

### 3.6.5. Aplicaciones

- diseño de redes
- backbones
- clustering
- depuración de grafos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Árboles de expansión mínima: Prim y Kruskal** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir MST con shortest path tree. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Aplicarlo directamente a grafos dirigidos sin formulación adecuada. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Pensar que el MST conserva todas las redundancias útiles. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un árbol de expansión mínima conecta todos los vértices de un grafo ponderado conexo con coste total mínimo y sin ciclos.

### 🔗 Conexiones con otros apartados

- [3.7 Union-Find](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)
- [1.4 Árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
- 8 Proyecto Final

### 🌐 Posibles relaciones con otras disciplinas

- **Redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)


---


<a id="3-7-union-find-y-componentes-conectadas"></a>

## 3.7. Union-Find y componentes conectadas

Union-Find mantiene particiones disjuntas y responde eficientemente si dos elementos pertenecen a la misma componente.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.7. Union-Find y componentes conectadas"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.7.1. Intuición y problema

Las operaciones find y union se aceleran con compresión de caminos y unión por rango/tamaño. Es especialmente útil cuando se procesan aristas incrementalmente.

### 3.7.2. Definición y estructura

Con ambas optimizaciones el coste amortizado es casi constante, O(alpha(n)), donde alpha es la inversa de Ackermann.

### 3.7.3. Formalización

Una forma compacta de expresar la idea central es:

```math
T_{\text{amortizado}}\approx O(\alpha(n))
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.7.4. Ejemplo razonado

Al procesar restricciones de un pose graph, Union-Find puede detectar si todas las poses pertenecen a una única componente antes de lanzar el optimizador.

### 3.7.5. Aplicaciones

- Kruskal
- componentes dinámicas
- validación de datasets
- fusión multi-robot

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Union-Find y componentes conectadas** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| No inicializar cada nodo como su propio conjunto. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar compresión/rango en datasets grandes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir conectividad no dirigida con alcanzabilidad dirigida. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Union-Find mantiene particiones disjuntas y responde eficientemente si dos elementos pertenecen a la misma componente.

### 🔗 Conexiones con otros apartados

- [3.6 MST](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)
- [6.8 Multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-8-slam-multi-robot)
- 8 Tests del proyecto

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica multi-robot** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)


---


<a id="3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico"></a>

## 3.8. Grafos dirigidos acíclicos y ordenamiento topológico

Un DAG representa dependencias sin ciclos. El ordenamiento topológico produce una secuencia donde toda dependencia aparece antes que aquello que depende de ella.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.8. Grafos dirigidos acíclicos y ordenamiento topológico"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 3.8.1. Intuición y problema

Puede obtenerse con DFS postorden o con el algoritmo de Kahn usando grados de entrada. Si no se pueden procesar todos los nodos existe un ciclo.

### 3.8.2. Definición y estructura

Un DAG no tiene un único orden topológico necesariamente. La solución expresa restricciones parciales, no un calendario único.

### 3.8.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 3.8.4. Ejemplo razonado

En un pipeline robótico, calibrar sensores puede preceder a estimar poses, que a su vez precede a optimizar y evaluar. Un DAG hace explícitas esas dependencias.

### 3.8.5. Aplicaciones

- pipelines
- build systems
- planificación de tareas
- workflows

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Grafos dirigidos acíclicos y ordenamiento topológico** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Aceptar un orden topológico en un grafo con ciclos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Interpretar el orden como duración temporal real. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No distinguir dependencia lógica de comunicación de datos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un DAG representa dependencias sin ciclos. El ordenamiento topológico produce una secuencia donde toda dependencia aparece antes que aquello que depende de ella.

### 🔗 Conexiones con otros apartados

- [4.4 Planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)
- 8 Arquitectura del proyecto

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Automatización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-9-flujo-maximo-y-cortes-minimos)


---


<a id="3-9-flujo-maximo-y-cortes-minimos"></a>

## 3.9. Flujo máximo y cortes mínimos

Los problemas de flujo modelan cuánta cantidad puede atravesar una red con capacidades. El teorema max-flow/min-cut conecta el máximo flujo posible con el cuello de botella mínimo que separa origen y destino.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.9. Flujo máximo y cortes mínimos"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 3.9.1. Intuición y problema

Cada arista tiene capacidad; el flujo debe respetar capacidades y conservación en nodos intermedios. Los algoritmos trabajan sobre redes residuales para encontrar aumentos.

### 3.9.2. Definición y estructura

Ford–Fulkerson es el marco básico; Edmonds–Karp usa BFS para elegir caminos aumentantes y obtiene complejidad polinómica.

### 3.9.3. Formalización

Una forma compacta de expresar la idea central es:

```math
\max |f|\;=\;\min \operatorname{cap}(S,T)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 3.9.4. Ejemplo razonado

Una red logística o de comunicación entre robots puede modelar ancho de banda o capacidad de transporte. El corte mínimo identifica conexiones críticas.

### 3.9.5. Aplicaciones

- logística
- bandwidth
- asignación de recursos
- análisis de vulnerabilidad

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Flujo máximo y cortes mínimos** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir peso de distancia con capacidad. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar la red residual. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Aplicar conservación de flujo a fuentes/sumideros como si fueran nodos internos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Los problemas de flujo modelan cuánta cantidad puede atravesar una red con capacidades. El teorema max-flow/min-cut conecta el máximo flujo posible con el cuello de botella mínimo que separa origen y destino.

### 🔗 Conexiones con otros apartados

- [3.1 BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
- [4.4 Planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)
- [4.5 Grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)

### 🌐 Posibles relaciones con otras disciplinas

- **Redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Investigación operativa** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Sistemas multi-robot** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades)


---


<a id="3-10-centralidad-pagerank-y-comunidades"></a>

## 3.10. Centralidad, PageRank y comunidades

Los grafos también sirven para analizar estructura global: qué nodos son importantes, cuáles actúan como puentes y qué grupos aparecen.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["3.10. Centralidad, PageRank y comunidades"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 3.10.1. Intuición y problema

La centralidad de grado mide conectividad local; betweenness cuenta participación en caminos mínimos; PageRank propaga importancia a través de enlaces; los métodos de comunidades buscan agrupaciones densamente conectadas.

### 3.10.2. Definición y estructura

Ninguna métrica significa 'importancia' universal. Debe elegirse según la pregunta y puede sesgarse por dirección, pesos y tamaño del grafo.

### 3.10.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 3.10.4. Ejemplo razonado

En un mapa topológico, betweenness puede detectar pasillos críticos; en un pose graph, medidas simples pueden seleccionar poses representativas para visualización o diagnóstico, sin sustituir criterios geométricos.

### 3.10.5. Aplicaciones

- análisis de redes
- selección de key nodes
- mapas semánticos
- diagnóstico

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Centralidad, PageRank y comunidades** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Usar PageRank en un grafo sin justificar la semántica de los enlaces. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Comparar centralidades sin normalización/contexto. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Interpretar comunidades como verdad física automática. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Los grafos también sirven para analizar estructura global: qué nodos son importantes, cuáles actúan como puentes y qué grupos aparecen.

### 🔗 Conexiones con otros apartados

- [4.5 Grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)
- 8 Visualización del proyecto

### 🌐 Posibles relaciones con otras disciplinas

- **IA** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Análisis de redes** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Robótica semántica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-1-por-que-los-grafos-son-importantes-en-robotica)


---


## 📝 Mini resumen del apartado 3

El apartado **3. Algoritmos fundamentales en grafos** conecta los siguientes conceptos:
- **3.1. Búsqueda en anchura: BFS**
- **3.2. Búsqueda en profundidad: DFS**
- **3.3. Caminos mínimos con Dijkstra**
- **3.4. Caminos mínimos con A***
- **3.5. Otros algoritmos de caminos mínimos**
- **3.6. Árboles de expansión mínima: Prim y Kruskal**
- **3.7. Union-Find y componentes conectadas**
- **3.8. Grafos dirigidos acíclicos y ordenamiento topológico**
- **3.9. Flujo máximo y cortes mínimos**
- **3.10. Centralidad, PageRank y comunidades**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="4-grafos-aplicados-a-robotica"></a>

# 4. Grafos aplicados a robótica

## 📚 Bibliografía y enlaces de interés

- [Nav2 — Smac Planner](https://docs.nav2.org/configuration/packages/configuring-smac-planner.html) — Documenta planificadores A* 2D, Hybrid-A* y State Lattice usados en navegación robótica.
- [OMPL — Available Planners](https://ompl.kavrakilab.org/planners.html) — Panorama de planificadores geométricos y basados en muestreo usados en planificación de movimiento.
- [OMPL — PRM](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1PRM.html) — Muestra explícitamente el roadmap como grafo de estados y conexiones válidas.
- [MoveIt — Motion Planning](https://moveit.picknik.ai/main/doc/concepts/motion_planning.html) — Conecta planificación de movimiento, espacios de configuración, colisiones y pipelines robóticos.
- [MoveIt — OMPL Planner](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html) — Describe cómo los movimientos pueden entenderse como aristas entre nodos/configuraciones.

## 🧠 Mapa del apartado 4

```mermaid
flowchart LR
    S4["4. Grafos aplicados a robótica"]
    S4 --> N4_1["4.1. Por qué los grafos son importantes en robótica"]
    S4 --> N4_2["4.2. Grafos para navegación"]
    S4 --> N4_3["4.3. Grafos para planificación de movimiento"]
    S4 --> N4_4["4.4. Grafos para planificación de tareas"]
    S4 --> N4_5["4.5. Grafos de conocimiento y grafos semánticos"]
    click N4_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-1-por-que-los-grafos-son-importantes-en-robotica" "Ir a 4.1"
    click N4_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion" "Ir a 4.2"
    click N4_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento" "Ir a 4.3"
    click N4_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas" "Ir a 4.4"
    click N4_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos" "Ir a 4.5"
```


<a id="4-1-por-que-los-grafos-son-importantes-en-robotica"></a>

## 4.1. Por qué los grafos son importantes en robótica

La robótica combina estados, acciones, lugares, observaciones y restricciones. Los grafos ofrecen un lenguaje común para representar todas esas relaciones sin obligar a usar la misma geometría en todos los problemas.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["4.1. Por qué los grafos son importantes en robótica"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 4.1.1. Intuición y problema

En navegación los nodos son lugares o celdas; en motion planning son configuraciones; en tareas son acciones; en SLAM son poses/landmarks; en conocimiento son entidades semánticas.

### 4.1.2. Definición y estructura

Esta reutilización conceptual permite transferir algoritmos: búsquedas, shortest paths, conectividad y optimización aparecen en capas distintas de un mismo robot.

### 4.1.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 4.1.4. Ejemplo razonado

Un robot móvil puede usar un costmap geométrico para A*, un grafo topológico de habitaciones para misión global y un pose graph para estimar su trayectoria.

### 4.1.5. Aplicaciones

- arquitecturas robóticas
- navegación
- manipulación
- percepción
- SLAM

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Por qué los grafos son importantes en robótica** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Creer que un único grafo debe representar todo el robot. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Mezclar costes y restricciones de capas diferentes sin unidades claras. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

La robótica combina estados, acciones, lugares, observaciones y restricciones. Los grafos ofrecen un lenguaje común para representar todas esas relaciones sin obligar a usar la misma geometría en todos los problemas.

### 🔗 Conexiones con otros apartados

- [4.2 Navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)
- [4.3 Motion planning](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)
- [4.4 Tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)
- 6 Graph SLAM

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)


---


<a id="4-2-grafos-para-navegacion"></a>

## 4.2. Grafos para navegación

En navegación, un grafo puede representar una red topológica de lugares o el grafo implícito generado al discretizar un costmap.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["4.2. Grafos para navegación"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 4.2.1. Intuición y problema

Los pesos pueden combinar distancia, coste de ocupación, riesgo, energía o preferencias. Dijkstra y A* resuelven rutas sobre esta estructura; planificadores modernos añaden cinemática y costes adicionales.

### 4.2.2. Definición y estructura

Una ruta global no es todavía un control ejecutable: debe convertirse en una trayectoria compatible con el robot y seguirse mediante control local.

### 4.2.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 4.2.4. Ejemplo razonado

Nav2 Smac 2D usa A* cost-aware; Hybrid-A* amplía el estado con orientación y primitivas de movimiento para vehículos con restricciones.

### 4.2.5. Aplicaciones

- ROS2 Nav2
- almacenes
- robots móviles
- exploración

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Grafos para navegación** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Ignorar orientación o radio de giro. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Tratar celdas desconocidas como libres sin política. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir path planning con seguimiento/control. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

En navegación, un grafo puede representar una red topológica de lugares o el grafo implícito generado al discretizar un costmap.

### 🔗 Conexiones con otros apartados

- [3.3 Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-3-caminos-minimos-con-dijkstra)
- [3.4 A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-4-caminos-minimos-con-astar)
- Controladores
- Gazebo

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Controladores** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)


---


## ➡️ Continuación de la hoja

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

> **Siguiente lectura recomendada:** [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)

---

[⬆️ Volver al índice de esta página](#indice-grafos-2)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
