<a id="inicio-grafos-7"></a>

# Grafos (7)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **8.1** y reúne el temario hasta **8.9**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Volver a Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))
- [Volver a Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))
- [Volver a Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))
- [Volver a Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- [Volver a Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))


<a id="indice-grafos-7"></a>

## 📑 Índice de esta página

8. [Proyecto Final: Graph SLAM 2D integrado](#8-proyecto-final-graph-slam-2d-integrado)
   - [8.1. Objetivo y requisitos del Proyecto Final](#8-1-objetivo-y-requisitos-del-proyecto-final)
   - [8.2. Arquitectura y organización del proyecto](#8-2-arquitectura-y-organizacion-del-proyecto)
   - [8.3. Trayectoria real y odometría ruidosa](#8-3-trayectoria-real-y-odometria-ruidosa)
   - [8.4. Construcción y validación del pose graph](#8-4-construccion-y-validacion-del-pose-graph)
   - [8.5. Cierres de bucle y outliers](#8-5-cierres-de-bucle-y-outliers)
   - [8.6. Optimización del grafo](#8-6-optimizacion-del-grafo)
   - [8.7. Tests, métricas y criterios de éxito](#8-7-tests-metricas-y-criterios-de-exito)
   - [8.8. Visualización, informe y demostración](#8-8-visualizacion-informe-y-demostracion)
   - [8.9. Conclusiones y ampliaciones](#8-9-conclusiones-y-ampliaciones)


<a id="8-proyecto-final-graph-slam-2d-integrado"></a>

# 8. Proyecto Final: Graph SLAM 2D integrado

## 📚 Bibliografía y enlaces de interés

- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Referencia central para modelar prior, odometría, loop closures y PoseSLAM.
- [g2o — A General Framework for Graph Optimization](https://ais.informatik.uni-freiburg.de/publications/papers/kuemmerle11icra.pdf) — Base conceptual para la optimización de funciones de error representadas como grafos.
- [SciPy — least_squares](https://docs.scipy.org/doc/scipy-1.16.2/reference/generated/scipy.optimize.least_squares.html) — Permite implementar una primera versión didáctica del optimizador en Python.
- [Ceres Solver — Non-linear Least Squares](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html) — Referencia para entender residual blocks, robustificación y optimización no lineal a escala mayor.
- [ORB-SLAM3](https://arxiv.org/abs/2007.11898) — Ejemplo real de cómo SLAM, cierre de bucle, estimación y mapas se integran en un sistema completo.

## 🧠 Mapa del apartado 8

```mermaid
flowchart LR
    S8["8. Proyecto Final: Graph SLAM 2D integrado"]
    S8 --> N8_1["8.1. Objetivo y requisitos del Proyecto Final"]
    S8 --> N8_2["8.2. Arquitectura y organización del proyecto"]
    S8 --> N8_3["8.3. Trayectoria real y odometría ruidosa"]
    S8 --> N8_4["8.4. Construcción y validación del pose graph"]
    S8 --> N8_5["8.5. Cierres de bucle y outliers"]
    S8 --> N8_6["8.6. Optimización del grafo"]
    S8 --> N8_7["8.7. Tests, métricas y criterios de éxito"]
    S8 --> N8_8["8.8. Visualización, informe y demostración"]
    S8 --> N8_9["8.9. Conclusiones y ampliaciones"]
    click N8_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-1-objetivo-y-requisitos-del-proyecto-final" "Ir a 8.1"
    click N8_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-2-arquitectura-y-organizacion-del-proyecto" "Ir a 8.2"
    click N8_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-3-trayectoria-real-y-odometria-ruidosa" "Ir a 8.3"
    click N8_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-4-construccion-y-validacion-del-pose-graph" "Ir a 8.4"
    click N8_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-5-cierres-de-bucle-y-outliers" "Ir a 8.5"
    click N8_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-6-optimizacion-del-grafo" "Ir a 8.6"
    click N8_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-7-tests-metricas-y-criterios-de-exito" "Ir a 8.7"
    click N8_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-8-visualizacion-informe-y-demostracion" "Ir a 8.8"
    click N8_9 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-9-conclusiones-y-ampliaciones" "Ir a 8.9"
```


<a id="8-1-objetivo-y-requisitos-del-proyecto-final"></a>

## 8.1. Objetivo y requisitos del Proyecto Final

El Proyecto Final construirá un sistema didáctico de Graph SLAM 2D que genere una trayectoria de referencia, simule odometría con deriva, construya un pose graph, añada cierres de bucle, optimice y evalúe el resultado.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.1. Objetivo y requisitos del Proyecto Final"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.1.1. Intuición y problema

Además del backend SLAM, el proyecto reutilizará conceptos generales de grafos para validar conectividad, analizar ciclos, extraer rutas y producir diagnósticos del grafo.

### 8.1.2. Definición y estructura

El entregable debe ser reproducible: semilla controlada, configuración, tests, métricas y figuras generadas automáticamente. La primera versión puede usar SciPy; una ampliación puede comparar GTSAM/g2o.

### 8.1.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.1.4. Ejemplo razonado

El usuario ejecuta un único comando y obtiene dataset sintético, grafo, trayectoria antes/después, métricas, tests y artefactos visuales.

### 8.1.5. Aplicaciones

- integración de conocimientos
- testing
- benchmarking
- SLAM didáctico

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Objetivo y requisitos del Proyecto Final** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Diseñar una demo que solo dibuja sin medir. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ocultar parámetros de ruido. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Mezclar ground truth con datos disponibles al optimizador. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El Proyecto Final construirá un sistema didáctico de Graph SLAM 2D que genere una trayectoria de referencia, simule odometría con deriva, construya un pose graph, añada cierres de bucle, optimice y evalúe el resultado.

### 🔗 Conexiones con otros apartados

- Todos los apartados 1–7
- Programación/Testing

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[8.2. Arquitectura y organización del proyecto](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-2-arquitectura-y-organizacion-del-proyecto)


---


<a id="8-2-arquitectura-y-organizacion-del-proyecto"></a>

## 8.2. Arquitectura y organización del proyecto

El proyecto debe dividirse en módulos claros: generación de datos, modelo SE(2), grafo/factores, optimizador, análisis de grafos, métricas, visualización y tests.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.2. Arquitectura y organización del proyecto"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.2.1. Intuición y problema

El pipeline completo se modelará también como un DAG de etapas para hacer explícitas dependencias y facilitar pruebas aisladas.

### 8.2.2. Definición y estructura

Cada módulo debe tener una interfaz pequeña y datos serializables para poder repetir experimentos sin regenerar todo.

### 8.2.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.2.4. Ejemplo razonado

Se propone una carpeta `proyecto_graph_slam_2d/` con `src/`, `tests/`, `configs/`, `outputs/` y un `main.py` orquestador.

### 8.2.5. Aplicaciones

- arquitectura de software
- reproducibilidad
- CI

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Arquitectura y organización del proyecto** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Script monolítico imposible de testear. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Funciones que dependen de variables globales. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Resultados no deterministas sin registrar semilla. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El proyecto debe dividirse en módulos claros: generación de datos, modelo SE(2), grafo/factores, optimizador, análisis de grafos, métricas, visualización y tests.

### 🔗 Conexiones con otros apartados

- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- [7.2 Tests](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-2-ejemplos-visuales-y-ejercicios)
- Programación

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **DevOps** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.3. Trayectoria real y odometría ruidosa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-3-trayectoria-real-y-odometria-ruidosa)


---


### 8.2.6. Estructura de carpetas prevista

```text
proyecto_graph_slam_2d/
├── README.md
├── pyproject.toml
├── configs/
│   └── default.yaml
├── src/
│   ├── se2.py
│   ├── dataset.py
│   ├── graph.py
│   ├── factors.py
│   ├── optimizer.py
│   ├── graph_analysis.py
│   ├── metrics.py
│   └── visualization.py
├── tests/
│   ├── test_se2.py
│   ├── test_factors.py
│   ├── test_graph.py
│   └── test_optimizer.py
└── outputs/
```

> **TODO:** materializar esta estructura en el repositorio durante la fase práctica del Proyecto Final.


<a id="8-3-trayectoria-real-y-odometria-ruidosa"></a>

## 8.3. Trayectoria real y odometría ruidosa

Se generará una trayectoria 2D cerrada o casi cerrada con poses (x,y,theta). A partir de ella se simulan mediciones relativas con ruido y sesgo para producir deriva acumulada.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.3. Trayectoria real y odometría ruidosa"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.3.1. Intuición y problema

La ground truth solo se usa para generar datos y evaluar; nunca como restricción del optimizador salvo en un experimento explícito de control.

### 8.3.2. Definición y estructura

Los incrementos se expresan en el frame de la pose correspondiente y se componen para reconstruir la odometría estimada.

### 8.3.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.3.4. Ejemplo razonado

Una trayectoria rectangular con curvas permite visualizar claramente cómo pequeños errores angulares provocan gran deriva al cerrar el circuito.

### 8.3.5. Aplicaciones

- simulación
- odometría
- evaluación

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Trayectoria real y odometría ruidosa** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Sumar desplazamientos locales como si fueran globales. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar ground truth dentro del solver. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No normalizar theta. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Se generará una trayectoria 2D cerrada o casi cerrada con poses (x,y,theta). A partir de ella se simulan mediciones relativas con ruido y sesgo para producir deriva acumulada.

### 🔗 Conexiones con otros apartados

- Matrices de Transformación
- [5.2 Residuales](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores)
- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)

### 🌐 Posibles relaciones con otras disciplinas

- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica móvil** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.4. Construcción y validación del pose graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-4-construccion-y-validacion-del-pose-graph)


---


<a id="8-4-construccion-y-validacion-del-pose-graph"></a>

## 8.4. Construcción y validación del pose graph

Cada pose será un nodo y cada odometría una arista/factor ponderado. Se añade un prior en la primera pose y se valida estructura antes de optimizar.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.4. Construcción y validación del pose graph"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.4.1. Intuición y problema

Los diagnósticos incluirán número de nodos/aristas, componentes mediante Union-Find/BFS, ciclos, grado y un MST opcional como backbone de depuración.

### 8.4.2. Definición y estructura

También se podrá ejecutar Dijkstra sobre el grafo ponderado para encontrar una ruta entre poses/keyframes como demostración de reutilización de algoritmos clásicos.

### 8.4.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.4.4. Ejemplo razonado

Un error de generación que deje una pose aislada debe detectarse en esta fase, no durante una optimización singular.

### 8.4.5. Aplicaciones

- validación
- diagnóstico
- reutilización de algoritmos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Construcción y validación del pose graph** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Optimizar un grafo desconectado sin detectarlo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir pesos de navegación con matrices de información. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Eliminar redundancias útiles porque no pertenecen al MST. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Cada pose será un nodo y cada odometría una arista/factor ponderado. Se añade un prior en la primera pose y se valida estructura antes de optimizar.

### 🔗 Conexiones con otros apartados

- [3.1 BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-1-busqueda-en-anchura-bfs)
- [3.6 MST](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)
- [3.7 Union-Find](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)
- [5.5 Prior](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Diagnóstico de sistemas** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.5. Cierres de bucle y outliers](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-5-cierres-de-bucle-y-outliers)


---


### 8.4.6. Diagnósticos obligatorios antes de optimizar

El programa deberá detenerse con un mensaje claro si detecta un problema estructural grave. Como mínimo comprobará:

- número esperado de poses;
- conectividad del pose graph;
- existencia de prior;
- matrices de información válidas;
- ausencia de `NaN`/`Inf`;
- índices de nodos válidos;
- presencia de al menos una restricción no secuencial para el experimento de cierre de bucle.

Además generará un informe con componentes, grados y ciclos.


<a id="8-5-cierres-de-bucle-y-outliers"></a>

## 8.5. Cierres de bucle y outliers

El proyecto añadirá al menos un cierre verdadero y permitirá inyectar un cierre falso para estudiar sensibilidad y robustez.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.5. Cierres de bucle y outliers"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.5.1. Intuición y problema

Los cierres deben llevar medición relativa e información. Se comparará el comportamiento sin robustez y con una pérdida robusta.

### 8.5.2. Definición y estructura

El experimento debe registrar residual del cierre, coste global y error de trayectoria para mostrar cuantitativamente el efecto.

### 8.5.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.5.4. Ejemplo razonado

Un loop closure entre pose final e inicial corrige deriva; un falso loop entre dos lugares incompatibles demostrará la necesidad de verificación/robustez.

### 8.5.5. Aplicaciones

- place recognition simulado
- robustez
- análisis de fallos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Cierres de bucle y outliers** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Ocultar outlier en datos sin etiquetarlo para evaluación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Comparar métodos con parámetros distintos sin control. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El proyecto añadirá al menos un cierre verdadero y permitirá inyectar un cierre falso para estudiar sensibilidad y robustez.

### 🔗 Conexiones con otros apartados

- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
- [6.7 Robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Estadística** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.6. Optimización del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-6-optimizacion-del-grafo)


---


<a id="8-6-optimizacion-del-grafo"></a>

## 8.6. Optimización del grafo

La primera implementación resolverá mínimos cuadrados no lineales sobre poses SE(2), con residuals de prior y between. Puede usar `scipy.optimize.least_squares` manteniendo explícita la formulación.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.6. Optimización del grafo"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.6.1. Intuición y problema

Se compararán al menos estado inicial y optimizado, coste por iteración cuando sea accesible, y efecto de pérdidas robustas. Una ampliación puede implementar Gauss–Newton didáctico o usar GTSAM.

### 8.6.2. Definición y estructura

El código debe separar packing/unpacking de estado, residuals y solver para que los tests puedan validar cada capa.

### 8.6.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.6.4. Ejemplo razonado

Tras añadir loop closure, la trayectoria debería redistribuir la deriva en lugar de mover solo la última pose.

### 8.6.5. Aplicaciones

- nonlinear least squares
- factor graphs
- estimación

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Optimización del grafo** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Optimizar ángulos sin tratamiento correcto. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No fijar gauge. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Interpretar éxito del solver como modelo válido. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

La primera implementación resolverá mínimos cuadrados no lineales sobre poses SE(2), con residuals de prior y between. Puede usar `scipy.optimize.least_squares` manteniendo explícita la formulación.

### 🔗 Conexiones con otros apartados

- [5.3–5.7 Optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)

### 🌐 Posibles relaciones con otras disciplinas

- **SciPy** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **GTSAM** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **g2o/Ceres** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.7. Tests, métricas y criterios de éxito](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-7-tests-metricas-y-criterios-de-exito)


---


<a id="8-7-tests-metricas-y-criterios-de-exito"></a>

## 8.7. Tests, métricas y criterios de éxito

El proyecto debe demostrar que funciona mediante tests y métricas, no solo una figura atractiva.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.7. Tests, métricas y criterios de éxito"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.7.1. Intuición y problema

Tests mínimos: composición/inversa SE(2), residual cero para medición perfecta, conectividad, detección de componente aislada, reducción de coste, mejora de ATE/RMSE y robustez ante outlier controlado.

### 8.7.2. Definición y estructura

Las métricas deben calcularse de forma reproducible y comparar odometría frente a optimización usando ground truth solo para evaluación.

### 8.7.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.7.4. Ejemplo razonado

Un test de regresión puede fijar una semilla y exigir que RMSE optimizado sea significativamente menor que el de odometría.

### 8.7.5. Aplicaciones

- pytest
- regresión
- benchmarking

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Tests, métricas y criterios de éxito** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Testear implementación con los mismos cálculos copiados. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar tolerancias frágiles. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Evaluar solo el coste interno y no error externo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El proyecto debe demostrar que funciona mediante tests y métricas, no solo una figura atractiva.

### 🔗 Conexiones con otros apartados

- [7.2 Ejercicios](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#7-2-ejemplos-visuales-y-ejercicios)
- Programación/Testing

### 🌐 Posibles relaciones con otras disciplinas

- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Métodos numéricos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.8. Visualización, informe y demostración](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-8-visualizacion-informe-y-demostracion)


---


### 8.7.6. Criterios de éxito mínimos

La ejecución de referencia deberá cumplir condiciones verificables, por ejemplo:

```text
todos los tests unitarios pasan
AND
coste_final < coste_inicial
AND
RMSE_optimizado < RMSE_odometria
AND
el grafo tiene una única componente
AND
la ejecución con semilla fija es reproducible
```

Los umbrales numéricos concretos se fijarán al implementar el dataset y quedarán documentados en los tests.


<a id="8-8-visualizacion-informe-y-demostracion"></a>

## 8.8. Visualización, informe y demostración

La salida visual debe explicar el proceso: ground truth, odometría, factores, loops y trayectoria optimizada, además de métricas y residuals relevantes.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.8. Visualización, informe y demostración"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.8.1. Intuición y problema

Las figuras deben generarse automáticamente y guardarse en `outputs/`. Un vídeo/GIF puede animar la construcción del grafo y la evolución de la optimización.

### 8.8.2. Definición y estructura

Puede usarse centralidad de grado/betweenness como diagnóstico visual opcional para resaltar poses estructuralmente interesantes, dejando claro que no sustituye criterios SLAM.

### 8.8.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.8.4. Ejemplo razonado

Una figura final de cuatro paneles permite comparar trayectoria, grafo, evolución del coste y error por pose.

### 8.8.5. Aplicaciones

- documentación
- demos
- comparación visual

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Visualización, informe y demostración** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Gráficas sin leyenda/unidades. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Escalas diferentes que hacen engañosa la comparación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Vídeo sin resultado cuantitativo asociado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

La salida visual debe explicar el proceso: ground truth, odometría, factores, loops y trayectoria optimizada, además de métricas y residuals relevantes.

### 🔗 Conexiones con otros apartados

- [3.10 Centralidad](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades)
- 02 Home visual

### 🌐 Posibles relaciones con otras disciplinas

- **Visualización de datos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Documentación** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[8.9. Conclusiones y ampliaciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-9-conclusiones-y-ampliaciones)


---


### 8.8.6. Artefactos finales previstos

> **TODO:** completar durante la fase práctica.

- `outputs/trayectorias.png`
- `outputs/pose_graph.png`
- `outputs/coste.png`
- `outputs/error_por_pose.png`
- `outputs/resumen_metricas.json`
- vídeo o GIF de la evolución del grafo/optimización.


<a id="8-9-conclusiones-y-ampliaciones"></a>

## 8.9. Conclusiones y ampliaciones

El cierre debe explicar qué conocimientos se integraron, qué supuestos simplifican el proyecto y cómo avanzar hacia un sistema real.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["8.9. Conclusiones y ampliaciones"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 8.9.1. Intuición y problema

Ampliaciones naturales: datos de Gazebo/ROS2, scan matching, loop closure visual, GTSAM/g2o, landmarks, multi-robot y comparación con ORB-SLAM3.

### 8.9.2. Definición y estructura

Cada ampliación debe enlazar a la wiki propietaria del conocimiento para evitar duplicación: ROS2 para comunicaciones, Gazebo para simulación, Visión por Computador para features/place recognition.

### 8.9.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 8.9.4. Ejemplo razonado

El proyecto didáctico se convierte así en puente entre teoría matemática y un stack robótico real.

### 8.9.5. Aplicaciones

- roadmap técnico
- integración multidisciplinar

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Conclusiones y ampliaciones** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Presentar la demo sintética como SLAM listo para producción. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Duplicar teoría de otras wikis en lugar de enlazarla. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El cierre debe explicar qué conocimientos se integraron, qué supuestos simplifican el proyecto y cómo avanzar hacia un sistema real.

### 🔗 Conexiones con otros apartados

- ROS2
- Gazebo
- Vision por Computador
- Manipulator Robot

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.


---


## 📝 Mini resumen del apartado 8

El apartado **8. Proyecto Final: Graph SLAM 2D integrado** conecta los siguientes conceptos:
- **8.1. Objetivo y requisitos del Proyecto Final**
- **8.2. Arquitectura y organización del proyecto**
- **8.3. Trayectoria real y odometría ruidosa**
- **8.4. Construcción y validación del pose graph**
- **8.5. Cierres de bucle y outliers**
- **8.6. Optimización del grafo**
- **8.7. Tests, métricas y criterios de éxito**
- **8.8. Visualización, informe y demostración**
- **8.9. Conclusiones y ampliaciones**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

---

[⬆️ Volver al índice de esta página](#indice-grafos-7)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
