<a id="inicio-grafos-4"></a>

# Grafos (4)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el subapartado **5.5** y reúne el temario hasta **6.2**.

## ⬅️ Páginas anteriores

- [Volver a Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Volver a Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))
- [Volver a Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

## ➡️ Páginas siguientes

- [Ir a Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- [Ir a Grafos (6)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- [Ir a Grafos (7)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))


<a id="indice-grafos-4"></a>

## 📑 Índice de esta página

5. [Continuación de Matemáticas para optimización en grafos](#5-5-priors-y-anclaje-del-grafo)
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)


<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

Las restricciones relativas no determinan necesariamente una referencia global única. Un pose graph puede trasladarse o rotarse completo sin cambiar errores relativos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.5. Priors y anclaje del grafo"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 5.5.1. Intuición y problema

Un prior fija o suavemente ancla una variable respecto a una referencia. El prior elimina la libertad gauge y hace el sistema observable respecto al marco elegido.

### 5.5.2. Definición y estructura

El prior también tiene incertidumbre: no siempre debe modelarse como una igualdad exacta. En GTSAM es un factor unario con su noise model.

### 5.5.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 5.5.4. Ejemplo razonado

Anclar la primera pose en el origen permite interpretar el resto de la trayectoria respecto al frame del mapa.

### 5.5.5. Aplicaciones

- PoseSLAM
- alineación de mapas
- calibración

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Priors y anclaje del grafo** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Olvidar el prior y obtener sistema singular. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar un prior excesivamente fuerte sin justificarlo. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Añadir varios priors inconsistentes. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Las restricciones relativas no determinan necesariamente una referencia global única. Un pose graph puede trasladarse o rotarse completo sin cambiar errores relativos.

### 🔗 Conexiones con otros apartados

- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
- [6.8 Multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-8-slam-multi-robot)
- 8 Proyecto Final

### 🌐 Posibles relaciones con otras disciplinas

- **Robótica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Álgebra lineal** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)


---


<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

Las relaciones entre poses y observaciones incluyen rotaciones, proyecciones y composiciones, por lo que el coste suele ser no lineal. Se resuelve iterativamente alrededor de una estimación.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.6. Optimización no lineal"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 5.6.1. Intuición y problema

Gauss–Newton linealiza residuales con Jacobianos y resuelve un sistema normal para obtener un incremento. Levenberg–Marquardt añade amortiguación y combina comportamiento de GN y descenso.

### 5.6.2. Definición y estructura

La solución depende de la inicialización y puede converger a mínimos locales. Un buen frontend y una geometría razonable siguen siendo importantes.

### 5.6.3. Formalización

Una forma compacta de expresar la idea central es:

```math
\left(J^\top J\right)\Delta x=-J^\top e,\qquad x\leftarrow x\boxplus\Delta x
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 5.6.4. Ejemplo razonado

Partiendo de odometría con deriva, cada iteración ajusta las poses para reducir simultáneamente errores de odometría y loop closure.

### 5.6.5. Aplicaciones

- SLAM
- bundle adjustment
- calibración
- ajuste de modelos

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Optimización no lineal** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Esperar mínimo global garantizado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Usar una inicialización arbitraria muy lejos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Parar por número fijo de iteraciones sin revisar convergencia. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Las relaciones entre poses y observaciones incluyen rotaciones, proyecciones y composiciones, por lo que el coste suele ser no lineal. Se resuelve iterativamente alrededor de una estimación.

### 🔗 Conexiones con otros apartados

- [5.7 Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-7-jacobianos-y-estructura-dispersa)
- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
- 8 Optimización

### 🌐 Posibles relaciones con otras disciplinas

- **Optimización numérica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-7-jacobianos-y-estructura-dispersa)


---


<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

El Jacobiano indica cómo cambia cada residual ante pequeños cambios de las variables. En grafos cada factor depende de pocas variables, por lo que el Jacobiano global contiene muchos ceros.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["5.7. Jacobianos y estructura dispersa"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 5.7.1. Intuición y problema

Esa dispersidad se hereda en las matrices normales/Hessianas aproximadas y permite resolver problemas con miles o millones de variables mediante álgebra dispersa y ordenamientos adecuados.

### 5.7.2. Definición y estructura

Los Jacobianos pueden obtenerse analíticamente, por diferencias finitas o autodiferenciación. Cada método intercambia complejidad, precisión y coste.

### 5.7.3. Formalización

Una forma compacta de expresar la idea central es:

```math
J_{ij}=\frac{\partial e_i}{\partial x_j}
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 5.7.4. Ejemplo razonado

Un factor entre x_i y x_j solo produce bloques no nulos en las columnas de esas poses; no afecta directamente a todas las demás.

### 5.7.5. Aplicaciones

- SLAM a gran escala
- bundle adjustment
- sparse least squares

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Jacobianos y estructura dispersa** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Construir matrices densas innecesariamente. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Implementar Jacobianos con frames/signos incorrectos. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No validar Jacobiano analítico contra diferencias finitas. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

El Jacobiano indica cómo cambia cada residual ante pequeños cambios de las variables. En grafos cada factor depende de pocas variables, por lo que el Jacobiano global contiene muchos ceros.

### 🔗 Conexiones con otros apartados

- [5.6 Optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal)
- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
- GTSAM/g2o/Ceres

### 🌐 Posibles relaciones con otras disciplinas

- **Álgebra lineal** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Computación científica** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-1-introduccion-a-slam)


---


## 📝 Mini resumen del apartado 5

El apartado **5. Matemáticas para optimización en grafos** conecta los siguientes conceptos:
- **5.1. De grafos normales a grafos de restricciones**
- **5.2. Variables, mediciones, predicciones y errores**
- **5.3. Funciones de coste y mínimos cuadrados**
- **5.4. Incertidumbre, covarianza y matriz de información**
- **5.5. Priors y anclaje del grafo**
- **5.6. Optimización no lineal**
- **5.7. Jacobianos y estructura dispersa**

La idea conjunta es que estos conceptos no son piezas aisladas: forman una progresión que se reutiliza en los apartados posteriores y, finalmente, en el Proyecto Final.

---

<a id="6-graph-slam-y-slam-basado-en-grafos"></a>

# 6. Graph SLAM y SLAM basado en grafos

## 📚 Bibliografía y enlaces de interés

- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Incluye PoseSLAM, loop closure, landmark-based SLAM y optimización de grafos de factores.
- [GTSAM — Documentation](https://gtsam.org/docs/) — Documentación oficial de la librería de fusión sensorial basada en factor graphs.
- [g2o — A General Framework for Graph Optimization](https://ais.informatik.uni-freiburg.de/publications/papers/kuemmerle11icra.pdf) — Describe optimización de SLAM y bundle adjustment como mínimos cuadrados sobre grafos.
- [ORB-SLAM3](https://arxiv.org/abs/2007.11898) — Referencia de un sistema SLAM visual/visual-inercial moderno con mapas múltiples, place recognition y optimización.

## 🧠 Mapa del apartado 6

```mermaid
flowchart LR
    S6["6. Graph SLAM y SLAM basado en grafos"]
    S6 --> N6_1["6.1. Introducción a SLAM"]
    S6 --> N6_2["6.2. Pose Graph SLAM"]
    S6 --> N6_3["6.3. Loop closure o cierre de bucle"]
    S6 --> N6_4["6.4. Landmarks en SLAM"]
    S6 --> N6_5["6.5. Error de observación pose-landmark"]
    S6 --> N6_6["6.6. Asociación de datos"]
    S6 --> N6_7["6.7. Funciones robustas"]
    S6 --> N6_8["6.8. SLAM multi-robot"]
    click N6_1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-1-introduccion-a-slam" "Ir a 6.1"
    click N6_2 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam" "Ir a 6.2"
    click N6_3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle" "Ir a 6.3"
    click N6_4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-4-landmarks-en-slam" "Ir a 6.4"
    click N6_5 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-5-error-de-observacion-pose-landmark" "Ir a 6.5"
    click N6_6 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-6-asociacion-de-datos" "Ir a 6.6"
    click N6_7 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-7-funciones-robustas" "Ir a 6.7"
    click N6_8 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#6-8-slam-multi-robot" "Ir a 6.8"
```


<a id="6-1-introduccion-a-slam"></a>

## 6.1. Introducción a SLAM

SLAM estima simultáneamente la trayectoria del robot y una representación del entorno a partir de sensores imperfectos. El reto central es que movimiento y mapa se condicionan mutuamente.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.1. Introducción a SLAM"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Ejemplo"]
```

### 6.1.1. Intuición y problema

El frontend extrae odometría, correspondencias y posibles cierres; el backend optimiza el estado global. Graph SLAM se centra especialmente en esta formulación estructurada de restricciones.

### 6.1.2. Definición y estructura

Sin observaciones absolutas, la odometría acumula deriva. Las observaciones repetidas aportan restricciones de largo alcance que redistribuyen el error.

### 6.1.3. Funcionamiento y consecuencias

La estructura anterior determina qué información puede propagarse o inferirse a través del grafo. Al cambiar dirección, pesos, conectividad o tipo de factor cambian también las propiedades del problema y los algoritmos válidos.

### 6.1.4. Ejemplo razonado

Un robot recorre un circuito y vuelve al inicio: la odometría no cierra exactamente; el loop closure detecta la revisita y la optimización corrige poses intermedias.

### 6.1.5. Aplicaciones

- navegación autónoma
- mapeado
- AR/VR
- drones

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Introducción a SLAM** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Confundir SLAM con solo mapeado. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Esperar que el backend arregle correspondencias falsas sistemáticas. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| No separar frontend de backend. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

SLAM estima simultáneamente la trayectoria del robot y una representación del entorno a partir de sensores imperfectos. El reto central es que movimiento y mapa se condicionan mutuamente.

### 🔗 Conexiones con otros apartados

- [6.2 Pose Graph](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)
- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
- Vision por Computador

### 🌐 Posibles relaciones con otras disciplinas

- [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.

### ➡️ Siguiente lectura recomendada

[6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#6-2-pose-graph-slam)


---


<a id="6-2-pose-graph-slam"></a>

## 6.2. Pose Graph SLAM

Pose Graph SLAM representa poses como variables y mediciones relativas como factores. Es una formulación compacta cuando no se optimizan landmarks explícitos.

### 🧠 Mapa del subapartado

```mermaid
flowchart LR
    A["6.2. Pose Graph SLAM"]
    A --> M1["Intuición"]
    M1 --> M2["Concepto"]
    M2 --> M3["Funcionamiento"]
    M3 --> M4["Formalización"]
    M4 --> M5["Ejemplo"]
```

### 6.2.1. Intuición y problema

Las aristas secuenciales suelen venir de odometría/scan matching; las no secuenciales de loop closures. Un prior fija el gauge.

### 6.2.2. Definición y estructura

El problema se resuelve minimizando la suma de errores ponderados. La topología del grafo determina qué variables están acopladas y la dispersidad del sistema.

### 6.2.3. Formalización

Una forma compacta de expresar la idea central es:

```math
x^\star=\arg\min_x \sum_{(i,j)\in E} e_{ij}(x)^\top\Omega_{ij}e_{ij}(x)
```

La expresión debe interpretarse junto con las hipótesis del problema; no sustituye la explicación conceptual anterior.

### 6.2.4. Ejemplo razonado

Una cadena x0-x1-x2-x3 con una arista x3-x0 contiene un ciclo; el error del cierre se reparte entre poses según pesos y geometría.

### 6.2.5. Aplicaciones

- LiDAR SLAM
- visual SLAM backend
- map matching

### 💻 Código principal

> **TODO:** desarrollar el código principal durante la revisión individual de este subapartado.

### 🖼️ Imagen principal

> **TODO:** crear o seleccionar la imagen principal durante la revisión individual de este subapartado.

### 🎥 Vídeo principal

> **TODO:** crear, grabar o enlazar el vídeo principal durante la revisión individual de este subapartado.

### 💡 Ideas importantes

- **Pose Graph SLAM** debe entenderse por su papel dentro del problema, no solo por memorizar una definición.
- La representación elegida condiciona qué algoritmos son correctos y eficientes.
- Las conexiones con los apartados siguientes son deliberadas: el concepto volverá a utilizarse en problemas más complejos.

### ⚠️ Errores comunes

| Error | Aclaración |
|---|---|
| Dar peso infinito a odometría. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Aceptar loop closures sin validación. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |
| Olvidar normalización angular. | Revisar las hipótesis, la semántica de nodos/aristas y las unidades antes de aplicar el algoritmo o la fórmula. |

### 📝 Mini resumen

Pose Graph SLAM representa poses como variables y mediciones relativas como factores. Es una formulación compacta cuando no se optimizan landmarks explícitos.

### 🔗 Conexiones con otros apartados

- [5.3 Coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-3-funciones-de-coste-y-minimos-cuadrados)
- [5.5 Prior](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-5-priors-y-anclaje-del-grafo)
- [6.3 Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)
- 8 Proyecto Final

### 🌐 Posibles relaciones con otras disciplinas

- [Vision por Computador](https://github.com/IvanCS-Chenfu/Vision-por-Computador/wiki) — utilizar esta wiki para la explicación profunda propia de esa disciplina y mantener aquí solo el contexto necesario.
- **Sensores** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.
- **Optimización** — relación conceptual que puede ampliarse cuando exista una hoja canónica específica.

### ➡️ Siguiente lectura recomendada

[6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)


---


## ➡️ Continuación de la hoja

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

- **6.3–6.6.** Loop closure o cierre de bucle → Asociación de datos.

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))

- **6.7–7.2.** Funciones robustas → Ejemplos visuales y ejercicios.

### [Grafos (7) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7))

- **8.1–8.9.** Objetivo y requisitos del Proyecto Final → Conclusiones y ampliaciones.

> **Siguiente lectura recomendada:** [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)

---

[⬆️ Volver al índice de esta página](#indice-grafos-4)
[🏠 Volver al índice principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
