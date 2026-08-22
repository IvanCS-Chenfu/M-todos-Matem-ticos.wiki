<a id="inicio-grafos-3"></a>

# Grafos (3)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **4.3** y reúne el temario hasta **5.4**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Volver a Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

## ➡️ Páginas siguientes

- [Ir a Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))
- [Ir a Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- [Ir a Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- [Ir a Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))


<a id="indice-grafos-3"></a>

## 📑 Índice de esta página

4. [Continuación de Grafos aplicados a robótica](#4-3-grafos-para-planificacion-de-movimiento)
   - [4.3. Grafos para planificación de movimiento](#4-3-grafos-para-planificacion-de-movimiento)
   - [4.4. Grafos para planificación de tareas](#4-4-grafos-para-planificacion-de-tareas)
   - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#5-4-incertidumbre-covarianza-y-matriz-de-informacion)


<a id="4-3-grafos-para-planificacion-de-movimiento"></a>

## 4.3. Grafos para planificación de movimiento

En planificación de movimiento los nodos representan configuraciones del robot y las aristas movimientos válidos libres de colisión.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["4.3. Grafos para planificación de movimiento"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 4.3.1. Intuición y problema

PRM construye un roadmap conectando muestras del espacio libre; RRT construye un árbol explorando rápidamente el espacio. Ambos convierten un problema geométrico continuo en una estructura discreta sobre la que se razona.

### 4.3.2. Definición y estructura

En manipuladores, el espacio relevante es el espacio articular; dos configuraciones cercanas pueden estar separadas por una colisión, por lo que una arista requiere validación geométrica.

### 4.3.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 4.3.4. Ejemplo razonado

MoveIt usa OMPL como pipeline habitual. Un planificador como PRM puede reutilizar un roadmap para múltiples consultas, mientras RRTConnect está orientado a resolver consultas de forma rápida.

### 4.3.5. Aplicaciones

- brazos robóticos
- robots móviles con cinemática
- planificación en alta dimensión

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Grafos para planificación de movimiento** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Planificar solo en espacio cartesiano ignorando articulaciones. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Asumir que interpolar extremos libres implica arista libre de colisión. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir path geométrico con trajectory temporal. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

En planificación de movimiento los nodos representan configuraciones del robot y las aristas movimientos válidos libres de colisión.

### 🔗 Conexiones con otros apartados

- [1.4 Árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#1-4-caminos-ciclos-conectividad-y-arboles)
- [4.2 Navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-2-grafos-para-navegacion)
- Manipulator Robot

### 🌐 Posibles relaciones con otras disciplinas

- [Manipulator Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [ROS2/MoveIt](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)


---


<a id="4-4-grafos-para-planificacion-de-tareas"></a>

## 4.4. Grafos para planificación de tareas

Las tareas de alto nivel se modelan como estados, acciones y dependencias. Un grafo permite separar qué debe hacerse de cómo se ejecuta físicamente cada acción.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["4.4. Grafos para planificación de tareas"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 4.4.1. Intuición y problema

Los DAG son apropiados para prerequisitos; grafos de estados describen transiciones; planners simbólicos añaden precondiciones y efectos. ROS2 Actions puede ejecutar tareas largas una vez planificadas.

### 4.4.2. Definición y estructura

Una misión puede depender de recursos y percepción: localizar objeto → navegar → agarrar → transportar → depositar. El grafo hace explícitas las dependencias y alternativas.

### 4.4.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 4.4.4. Ejemplo razonado

En un almacén, 'transportar caja' no puede ejecutarse antes de localizar y agarrar la caja. Un ciclo de prerequisitos señalaría una especificación inconsistente.

### 4.4.5. Aplicaciones

- misiones robóticas
- automatización
- behavior trees
- planificación simbólica

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Grafos para planificación de tareas** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Mezclar dependencia lógica con secuencia fija. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar condiciones de fallo/recuperación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Crear ciclos imposibles de satisfacer. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Las tareas de alto nivel se modelan como estados, acciones y dependencias. Un grafo permite separar qué debe hacerse de cómo se ejecuta físicamente cada acción.

### 🔗 Conexiones con otros apartados

- [3.8 DAG](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
- ROS2 Actions
- [4.3 Motion planning](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-3-grafos-para-planificacion-de-movimiento)

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **N8N/Automatización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **IA** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)


---


<a id="4-5-grafos-de-conocimiento-y-grafos-semanticos"></a>

## 4.5. Grafos de conocimiento y grafos semánticos

Un grafo semántico representa entidades y relaciones con significado: objetos, lugares, personas, capacidades o propiedades.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["4.5. Grafos de conocimiento y grafos semánticos"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 4.5.1. Intuición y problema

Las aristas pueden estar etiquetadas como 'está_en', 'encima_de', 'observado_por' o 'puede_agarrar'. Esto permite consultas relacionales que complementan la geometría.

### 4.5.2. Definición y estructura

En robótica, la percepción aporta entidades; el grafo mantiene relaciones persistentes; un planificador consulta el conocimiento para tomar decisiones.

### 4.5.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 4.5.4. Ejemplo razonado

Si la cámara detecta una taza sobre una mesa en la cocina, el sistema puede crear nodos taza/mesa/cocina y relaciones que después utiliza una tarea de manipulación.

### 4.5.5. Aplicaciones

- scene graphs
- robots domésticos
- razonamiento
- percepción semántica

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Grafos de conocimiento y grafos semánticos** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir confianza perceptual con una relación cierta. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No versionar relaciones que cambian en el tiempo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Duplicar entidades por fallos de asociación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un grafo semántico representa entidades y relaciones con significado: objetos, lugares, personas, capacidades o propiedades.

### 🔗 Conexiones con otros apartados

- [3.10 Centralidad](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-10-centralidad-pagerank-y-comunidades)
- Vision por Computador
- Manipulator Robot

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **IA** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Bases de conocimiento** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-1-de-grafos-normales-a-grafos-de-restricciones)


---


## 📝 Mini resumen del apartado 4

El apartado **4. Grafos aplicados a robótica** conecta los siguientes conceptos:
- **4.1. Por qué los grafos son importantes en robótica**
- **4.2. Grafos para navegación**
- **4.3. Grafos para planificación de movimiento**
- **4.4. Grafos para planificación de tareas**
- **4.5. Grafos de conocimiento y grafos semánticos**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

## 📚 Bibliografía y enlaces de interés

- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Introducción práctica a variables, factores, priors, PoseSLAM, landmarks y optimización no lineal.
- [Ceres Solver — Non-linear Least Squares](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html) — Formula mínimos cuadrados no lineales robustificados y explica residual blocks y loss functions.
- [SciPy — least_squares](https://docs.scipy.org/doc/scipy-1.16.2/reference/generated/scipy.optimize.least_squares.html) — Referencia para mínimos cuadrados no lineales, pérdidas robustas y Jacobianos dispersos.
- [g2o — A General Framework for Graph Optimization](https://ais.informatik.uni-freiburg.de/publications/papers/kuemmerle11icra.pdf) — Paper clásico sobre formulación y resolución de problemas de optimización representados mediante grafos.

## 🧠 Mapa del apartado 5

```mermaid
flowchart LR
    S5["5. Matemáticas para optimización en grafos"]
    S5 --> N5_1["5.1. De grafos normales a grafos de restricciones"]
    S5 --> N5_2["5.2. Variables, mediciones, predicciones y errores"]
    S5 --> N5_3["5.3. Funciones de coste y mínimos cuadrados"]
    S5 --> N5_4["5.4. Incertidumbre, covarianza y matriz de información"]
    S5 --> N5_5["5.5. Priors y anclaje del grafo"]
    S5 --> N5_6["5.6. Optimización no lineal"]
    S5 --> N5_7["5.7. Jacobianos y estructura dispersa"]
    click N5_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-1-de-grafos-normales-a-grafos-de-restricciones" "Ir a 5.1"
    click N5_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores" "Ir a 5.2"
    click N5_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados" "Ir a 5.3"
    click N5_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-4-incertidumbre-covarianza-y-matriz-de-informacion" "Ir a 5.4"
    click N5_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo" "Ir a 5.5"
    click N5_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal" "Ir a 5.6"
    click N5_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-7-jacobianos-y-estructura-dispersa" "Ir a 5.7"
```


<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

En un grafo de optimización los nodos dejan de ser solo entidades y pasan a representar variables desconocidas; las aristas/factores codifican mediciones o restricciones que deben ser satisfechas aproximadamente.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.1. De grafos normales a grafos de restricciones"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 5.1.1. Intuición y problema

Cada factor conecta las variables de las que depende su residual. Un prior conecta una variable con conocimiento absoluto; una odometría conecta dos poses; una observación conecta pose y landmark.

### 5.1.2. Definición y estructura

El grafo captura la estructura de dependencia del problema, mientras la función de coste cuantifica cuánto incumple cada restricción una estimación candidata.

### 5.1.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 5.1.4. Ejemplo razonado

En PoseSLAM, x_i son poses y z_ij son transformaciones relativas medidas. El objetivo es encontrar poses globalmente coherentes con todas las mediciones.

### 5.1.5. Aplicaciones

- SLAM
- bundle adjustment
- calibración
- sensor fusion

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **De grafos normales a grafos de restricciones** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Interpretar cada arista como conexión física. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar que una medición tiene incertidumbre. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Confundir estructura del grafo con valores numéricos del estado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

En un grafo de optimización los nodos dejan de ser solo entidades y pasan a representar variables desconocidas; las aristas/factores codifican mediciones o restricciones que deben ser satisfechas aproximadamente.

### 🔗 Conexiones con otros apartados

- [5.2 Residuales](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores)
- [6.2 Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
- GTSAM

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-2-variables-mediciones-predicciones-y-errores)


---


<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

Un optimizador compara lo medido con lo que el modelo predice para una estimación actual. Esa diferencia, expresada correctamente en el espacio del problema, es el residual.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.2. Variables, mediciones, predicciones y errores"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 5.2.1. Intuición y problema

Si z_ij mide la transformación de i a j y x_i,x_j son poses estimadas, el modelo predice una transformación relativa entre ambas. El residual debe medir la discrepancia entre predicción y medición.

### 5.2.2. Definición y estructura

En poses no basta restar coordenadas sin respetar la geometría de rotaciones. En SE(2)/SE(3) se utilizan composición, inversa y mapas apropiados; la teoría completa de transformaciones debe enlazarse a la hoja de Matrices de Transformación.

### 5.2.3. Formalización

Una forma compacta de expresar la idea central es:

```math
e_{ij}(x_i,x_j)=z_{ij}\ominus h(x_i,x_j)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 5.2.4. Ejemplo razonado

Una odometría que dice 'avancé 1 m' se compara con el desplazamiento relativo inducido por las poses estimadas; el error cambia en cada iteración.

### 5.2.5. Aplicaciones

- PoseSLAM
- calibración
- estimación de estado

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Variables, mediciones, predicciones y errores** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Restar ángulos sin normalizar. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Comparar magnitudes con unidades incompatibles. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Definir residual en el frame equivocado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Un optimizador compara lo medido con lo que el modelo predice para una estimación actual. Esa diferencia, expresada correctamente en el espacio del problema, es el residual.

### 🔗 Conexiones con otros apartados

- Matrices de Transformación
- [5.3 Función de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
- [6.5 Pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-5-error-de-observacion-pose-landmark)

### 🌐 Posibles relaciones con otras disciplinas

- **Métodos Matemáticos** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)


---


<a id="5-3-funciones-de-coste-y-minimos-cuadrados"></a>

## 5.3. Funciones de coste y mínimos cuadrados

Los residuales individuales se agregan en una función de coste. En mínimos cuadrados se penaliza su norma al cuadrado, normalmente ponderada por incertidumbre.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.3. Funciones de coste y mínimos cuadrados"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 5.3.1. Intuición y problema

El coste de un factor puede escribirse eᵀΩe, donde Ω es la matriz de información. El coste total suma factores y el optimizador busca el estado x que lo minimiza.

### 5.3.2. Definición y estructura

El cuadrado hace el problema tratable y conecta con modelos gaussianos, pero penaliza mucho outliers; por eso más adelante se introducen pérdidas robustas.

### 5.3.3. Formalización

Una forma compacta de expresar la idea central es:

```math
F(x)=\sum_k e_k(x)^\top \Omega_k e_k(x)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 5.3.4. Ejemplo razonado

Un loop closure incorrecto con residual enorme puede deformar toda la trayectoria si se trata como una medición gaussiana fiable.

### 5.3.5. Aplicaciones

- estimación
- regresión
- SLAM
- bundle adjustment

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Funciones de coste y mínimos cuadrados** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Sumar residuales vectoriales sin norma. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Ignorar escalado entre metros y radianes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Interpretar coste bajo como garantía de modelo correcto. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Los residuales individuales se agregan en una función de coste. En mínimos cuadrados se penaliza su norma al cuadrado, normalmente ponderada por incertidumbre.

### 🔗 Conexiones con otros apartados

- [5.4 Información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
- [5.6 No lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)
- [6.7 Robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas)

### 🌐 Posibles relaciones con otras disciplinas

- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Estadística** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-4-incertidumbre-covarianza-y-matriz-de-informacion)


---


<a id="5-4-incertidumbre-covarianza-y-matriz-de-informacion"></a>

## 5.4. Incertidumbre, covarianza y matriz de información

No todas las mediciones son igual de fiables. La covarianza describe incertidumbre y la matriz de información pondera cuánto debe influir un residual.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.4. Incertidumbre, covarianza y matriz de información"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 5.4.1. Intuición y problema

En el caso gaussiano Ω=Σ⁻¹. Una varianza pequeña implica gran información y penalización fuerte; una varianza grande reduce la influencia de esa componente.

### 5.4.2. Definición y estructura

Las matrices permiten modelar correlaciones entre componentes. Elegir pesos arbitrariamente puede producir soluciones matemáticamente optimizadas pero físicamente incorrectas.

### 5.4.3. Formalización

Una forma compacta de expresar la idea central es:

```math
\Omega=\Sigma^{-1}
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 5.4.4. Ejemplo razonado

Una odometría puede ser precisa en traslación corta y peor en orientación; un loop closure visual puede tener otro patrón de incertidumbre.

### 5.4.5. Aplicaciones

- sensor fusion
- SLAM
- calibración
- estimación

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Incertidumbre, covarianza y matriz de información** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir covarianza con información. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar cero varianza. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Asignar el mismo peso a sensores con ruido muy diferente. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

No todas las mediciones son igual de fiables. La covarianza describe incertidumbre y la matriz de información pondera cuánto debe influir un residual.

### 🔗 Conexiones con otros apartados

- [5.3 Coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
- [5.5 Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)
- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)

### 🌐 Posibles relaciones con otras disciplinas

- **Probabilidad** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Sensores** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)


---


## ➡️ Continuación de la hoja

### [Grafos (4) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

- **5.5–6.2.** Priors y anclaje del grafo → Pose Graph SLAM.

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

- **6.3–6.6.** Loop closure o cierre de bucle → Asociación de datos.

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))

- **6.7–7.2.** Funciones robustas → Ejemplos visuales y ejercicios.

### [Grafos (7) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))

- **8.1–8.9.** Objetivo y requisitos del Proyecto Final → Conclusiones y ampliaciones.

> **Siguiente lectura recomendada:** [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)

---

[⬆️ Volver al índice de esta página](#indice-grafos-3)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
