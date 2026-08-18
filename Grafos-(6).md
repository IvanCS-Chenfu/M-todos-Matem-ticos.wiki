<a id="grafos-6"></a>

# Grafos (6)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **7** y reúne el temario hasta el apartado **8.4**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

[Volver a la página 5 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

---

<a id="indice-grafos-6"></a>

## 📑 Índice de esta sexta página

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

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

Las hojas anteriores han construido la base matemática y algorítmica necesaria para comprender la optimización de grafos:

```text
variables

mediciones

predicciones

residuos

covarianzas

matrices de información

Jacobianos

mínimos cuadrados

Gauss-Newton

Levenberg-Marquardt

estructura dispersa

loop closures

asociación de datos

funciones robustas

SLAM multi-robot
```

Este capítulo conecta esos conceptos con herramientas reales de robótica y visión por computador.

El objetivo ya no será únicamente implementar cada operación desde cero.

También se estudiará cómo:

- elegir una librería adecuada;
- traducir un modelo matemático a su API;
- instalar dependencias;
- reproducir experimentos;
- utilizar conjuntos de datos;
- comparar resultados;
- integrar el optimizador con sensores y middleware;
- preparar ejercicios progresivos;
- diseñar un proyecto final;
- documentar correctamente un TFG.

La idea general del capítulo es:

```text
teoría matemática

→ implementación propia

→ librería de optimización

→ sistema de SLAM completo

→ integración con ROS2 y simulación

→ evaluación experimental

→ proyecto final
```

```mermaid
flowchart LR
    T["Teoría de grafos<br/>y mínimos cuadrados"]
    I["Implementación propia"]
    L["Librerías de optimización"]
    S["Sistemas SLAM completos"]
    R["ROS2 y sensores"]
    G["Gazebo y datasets"]
    E["Evaluación"]
    P["Proyecto final"]

    T --> I
    I --> L
    L --> S
    S --> R
    R --> G
    G --> E
    E --> P
```

En este capítulo se distinguirán tres niveles.

| Nivel | Objetivo |
|---|---|
| Matemático | Comprender el coste, los residuos, los Jacobianos y la incertidumbre |
| Algorítmico | Implementar y depurar un optimizador |
| De sistema | Integrar sensores, front-end, back-end, comunicación y visualización |

> **Idea principal:**  
> Una librería no sustituye la comprensión matemática. La librería automatiza estructuras, derivadas, sistemas lineales y estrategias numéricas, pero el usuario sigue siendo responsable de definir correctamente las variables, mediciones, marcos, incertidumbres, asociaciones y condiciones de gauge.

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

En robótica existen herramientas con objetivos muy diferentes.

Algunas son optimizadores genéricos.

Otras representan explícitamente grafos de factores.

Otras implementan un sistema de SLAM completo.

```text
optimizador genérico:
SciPy
Ceres Solver

optimizador de grafos:
g2o
GTSAM

sistema SLAM completo:
ORB-SLAM3
Cartographer
RTAB-Map
```

Esta clasificación evita una confusión frecuente.

```text
Ceres no es ORB-SLAM3

g2o no es un sensor

GTSAM no detecta características por sí solo

SciPy no crea automáticamente un pose graph

Cartographer no es únicamente un optimizador

RTAB-Map no es únicamente detección de loop closure
```

La cadena completa puede representarse como:

```mermaid
flowchart LR
    S["Sensores<br/>cámara · LiDAR · IMU · odometría"]
    F["Front-end<br/>features · scan matching · tracking"]
    D["Asociación de datos<br/>correspondencias · loop closure"]
    G["Grafo<br/>poses · landmarks · submapas"]
    R["Factores<br/>prior · odometría · observaciones"]
    O["Optimizador<br/>GN · LM · Dogleg · iSAM2"]
    C["Trayectoria corregida"]
    M["Mapa coherente"]

    S --> F
    F --> D
    D --> G
    G --> R
    R --> O
    O --> C
    O --> M
```

La primera versión de esta hoja no obligará a instalar todas las dependencias complejas.

El orden recomendado será:

```text
primero:
SciPy

después:
GTSAM mediante Python

ampliación:
g2o y Ceres en C++

sistemas completos:
ORB-SLAM3, Cartographer y RTAB-Map
```

---

### 7.1.1. Objetivo del apartado

El objetivo es conocer qué herramienta resulta adecuada para cada problema.

No se pretende dominar todas las APIs en una única hoja.

Se pretende poder responder preguntas como:

```text
¿quiero aprender el algoritmo?

¿quiero resolver un pose graph pequeño?

¿necesito optimización incremental?

¿necesito bundle adjustment?

¿quiero un sistema visual completo?

¿quiero SLAM 2D con LiDAR?

¿quiero RGB-D y ROS2?

¿necesito integrar un proyecto de TFG?
```

---

### 7.1.2. Qué aprenderás

Al finalizar este apartado deberías poder:

1. distinguir optimizador y sistema SLAM;
2. clasificar g2o, GTSAM, Ceres y SciPy;
3. clasificar ORB-SLAM3, Cartographer y RTAB-Map;
4. relacionar cada herramienta con los conceptos matemáticos anteriores;
5. identificar variables y factores en cada API;
6. distinguir optimización batch e incremental;
7. distinguir derivadas analíticas, numéricas y automáticas;
8. seleccionar Gauss-Newton, Levenberg-Marquardt o Dogleg;
9. reconocer el papel de la estructura dispersa;
10. reconocer el complemento de Schur;
11. utilizar funciones robustas;
12. comprender los manifolds;
13. fijar correctamente el gauge;
14. valorar la facilidad de instalación;
15. valorar el lenguaje de programación;
16. valorar la madurez de las bindings de Python;
17. valorar la integración con ROS2;
18. distinguir librería mantenida y proyecto con mantenimiento limitado;
19. reconocer implicaciones de licencia;
20. conocer las dependencias principales;
21. crear un entorno Python reproducible;
22. preparar un proyecto CMake;
23. interpretar un ejemplo mínimo de SciPy;
24. interpretar un ejemplo mínimo de GTSAM;
25. interpretar un ejemplo mínimo de g2o;
26. interpretar un ejemplo mínimo de Ceres;
27. interpretar la ejecución de ORB-SLAM3;
28. interpretar una configuración de Cartographer;
29. interpretar una ejecución de RTAB-Map;
30. comparar ventajas y desventajas;
31. seleccionar una herramienta para un TFG;
32. separar front-end y back-end;
33. relacionar OpenCV con el front-end;
34. relacionar ROS2 con la comunicación;
35. relacionar TF2 con los marcos;
36. relacionar Gazebo con la simulación;
37. utilizar datasets para evaluar;
38. definir métricas;
39. registrar versiones;
40. crear scripts de instalación;
41. documentar parámetros;
42. evitar dependencias innecesarias;
43. planificar ampliaciones futuras;
44. reconocer errores comunes;
45. preparar ejemplos por librería;
46. interpretar el pipeline visual;
47. decidir si un vídeo aporta valor;
48. resumir la elección de herramientas;
49. conectar el apartado con las hojas anteriores;
50. preparar los ejercicios y el proyecto final.

---

### 7.1.3. Tres categorías de herramientas

#### Optimizadores numéricos generales

Reciben un vector de parámetros y una función de coste o de residuos.

Ejemplos:

```text
SciPy

Ceres Solver
```

El usuario debe organizar explícitamente:

- índices;
- variables;
- bloques de parámetros;
- conectividad;
- gauge;
- residuos;
- visualización.

#### Optimizadores de grafos o factores

Representan de forma explícita:

```text
variables

factores

modelos de ruido

valores iniciales
```

Ejemplos:

```text
g2o

GTSAM
```

#### Sistemas completos de SLAM

Incluyen, además del back-end:

- lectura de sensores;
- tracking;
- extracción de características;
- scan matching;
- place recognition;
- loop closure;
- gestión de mapas;
- visualización;
- persistencia.

Ejemplos:

```text
ORB-SLAM3

Cartographer

RTAB-Map
```

---

### 7.1.4. Criterios de selección

Una herramienta debe elegirse por requisitos, no por popularidad.

| Criterio | Pregunta |
|---|---|
| Objetivo docente | ¿Se quiere ver cada ecuación? |
| Tamaño del problema | ¿Decenas, miles o millones de variables? |
| Tipo de problema | ¿Pose graph, bundle adjustment, sensor fusion o scan matching? |
| Ejecución | ¿Batch o incremental? |
| Lenguaje | ¿Python o C++? |
| Derivadas | ¿Analíticas, numéricas o automáticas? |
| Estructura | ¿La API representa factores explícitamente? |
| Robustez | ¿Incluye kernels robustos? |
| Manifolds | ¿Trabaja correctamente en $SO(3)$ y $SE(3)$? |
| Sensores | ¿Cámara, LiDAR, IMU, RGB-D? |
| ROS2 | ¿Existe integración mantenida? |
| Licencia | ¿Es compatible con el proyecto? |
| Mantenimiento | ¿La herramienta recibe actualizaciones? |
| Reproducibilidad | ¿Puede fijarse la versión con facilidad? |
| Instalación | ¿Compila de forma razonable en el sistema objetivo? |

---

### 7.1.5. Núcleo matemático común

Todas las herramientas terminan resolviendo alguna variante de:

```math
Y^*
=
\arg\min_Y
\sum_i
\rho_i
\left(
e_i(Y)^T
\Omega_i
e_i(Y)
\right)
```

donde:

- $Y$ contiene las variables;
- $e_i$ es el residuo;
- $\Omega_i$ es la información;
- $\rho_i$ es una pérdida opcionalmente robusta.

La diferencia principal está en quién construye cada elemento.

| Herramienta | Variables | Factores | Jacobianos | Sistema lineal |
|---|---|---|---|---|
| Implementación propia | Usuario | Usuario | Usuario | Usuario |
| SciPy | Usuario | Implícitos en residuos | Usuario o diferencias finitas | SciPy |
| Ceres | Bloques de parámetros | Bloques residuales | Auto, analítico o numérico | Ceres |
| g2o | Vértices | Aristas | Tipo de arista | g2o |
| GTSAM | `Values` | `FactorGraph` | Factor o expresiones | GTSAM |
| Sistemas SLAM | Internos | Internos | Internos | Back-end integrado |

---

### 7.1.6. Variables y estado

En las hojas anteriores se han utilizado:

```text
pose 2D:
[x, y, theta]

pose 3D:
traslación + rotación

landmark:
[x, y] o [x, y, z]

calibración

bias de IMU

transformación entre mapas
```

Las librerías representan estas variables de forma diferente.

```text
g2o:
VertexSE2, VertexSE3, vertices personalizados

GTSAM:
Pose2, Pose3, Point2, Point3, imuBias, Values

Ceres:
arrays o bloques de parámetros

SciPy:
un único vector NumPy

ORB-SLAM3:
KeyFrames, MapPoints, Atlas y estados internos

Cartographer:
trajectory nodes, submaps y estados de sensores

RTAB-Map:
nodes, links, signatures, poses y mapas
```

---

### 7.1.7. Factores y restricciones

Los factores ya estudiados aparecen con nombres distintos.

| Concepto de la wiki | g2o | GTSAM | Ceres | SciPy |
|---|---|---|---|---|
| Prior | Arista unaria o vértice fijo | `PriorFactor` | Residual block o parámetro constante | Residuo añadido |
| Odometría | `EdgeSE2` o `EdgeSE3` | `BetweenFactor` | Residual block entre dos poses | Bloque de residuos |
| Pose-landmark | Arista personalizada o tipos SLAM | `BearingRangeFactor`, `ProjectionFactor` | Residual block | Residuo manual |
| Loop closure | Arista pose-pose | `BetweenFactor` | Residual block | Residuo manual |
| Kernel robusto | `RobustKernel` | Modelo robusto | `LossFunction` | `loss` en `least_squares` |
| Gauge | Vértice fijo | Prior | Parámetro constante o prior | Variable eliminada o prior |

---

### 7.1.8. Residuos y modelos de ruido

La API no elimina la necesidad de definir correctamente:

```math
e_i
=
z_i-\hat z_i
```

o, en un grupo de Lie:

```math
e_i
=
\operatorname{Log}
\left(
Z_i^{-1}
\hat Z_i
\right)
```

También debe definirse:

```math
\Omega_i
=
\Sigma_i^{-1}
```

Errores frecuentes:

```text
usar grados en lugar de radianes

invertir la transformación

intercambiar origen y destino

no normalizar ángulos

usar covarianzas irreales

duplicar el peso

olvidar blanquear el residuo
```

---

### 7.1.9. Jacobianos

Las opciones habituales son:

#### Jacobianos analíticos

El usuario deriva:

```math
J_i
=
\frac{\partial e_i}{\partial Y}
```

Ventajas:

- control completo;
- alta eficiencia;
- estructura conocida.

Inconvenientes:

- mayor probabilidad de errores;
- mantenimiento más difícil.

#### Diferencias finitas

La librería perturba cada parámetro.

Ventajas:

- implementación rápida.

Inconvenientes:

- más evaluaciones;
- elección delicada del paso;
- problemas en manifolds;
- menor precisión.

#### Diferenciación automática

El usuario escribe el residuo con tipos genéricos.

La librería propaga derivadas exactas mediante el programa.

Ventajas:

- menos derivación manual;
- precisión;
- buena productividad.

Inconvenientes:

- coste de compilación;
- plantillas complejas;
- necesidad de escribir funciones compatibles.

---

### 7.1.10. Estructura dispersa

Un factor solo depende de pocas variables.

Por ello, el Jacobiano global contiene muchos ceros.

```math
J
=
\begin{bmatrix}
J_{00} & 0 & 0 & \cdots\\
J_{10} & J_{11} & 0 & \cdots\\
0 & J_{21} & J_{22} & \cdots
\end{bmatrix}
```

Las herramientas especializadas explotan esta estructura.

```text
g2o:
solvers por bloques y backends dispersos

GTSAM:
eliminación de variables, factores gaussianos y Bayes trees

Ceres:
solvers dispersos y complemento de Schur

SciPy:
jac_sparsity y solvers de mínimos cuadrados,
pero sin semántica de grafo
```

---

### 7.1.11. Gauss-Newton

Gauss-Newton aproxima:

```math
H
\approx
J^T\Omega J
```

y resuelve:

```math
H\Delta Y
=
-g
```

con:

```math
g
=
J^T\Omega e
```

Aparece de forma directa en:

- g2o;
- GTSAM;
- RTAB-Map mediante backends;
- algunos modos de sistemas SLAM;
- implementaciones manuales.

---

### 7.1.12. Levenberg-Marquardt

Levenberg-Marquardt introduce damping:

```math
\left(
H+\lambda D
\right)
\Delta Y
=
-g
```

Se utiliza en:

- g2o;
- GTSAM;
- Ceres;
- implementaciones propias;
- optimizadores internos de SLAM.

Es una elección habitual cuando la inicialización no es suficientemente buena para Gauss-Newton puro.

---

### 7.1.13. Dogleg y trust region

Dogleg combina:

- dirección de descenso más pronunciado;
- dirección de Gauss-Newton;
- una región de confianza.

Está disponible en:

- GTSAM;
- Ceres;
- algunas configuraciones de otros backends.

Este método no se ha desarrollado con el mismo detalle en las hojas anteriores.

Debe nombrarse como una ampliación de los métodos de región de confianza.

---

### 7.1.14. Optimización batch e incremental

#### Batch

Se reoptimiza el problema completo.

Adecuado para:

- ejercicios;
- datasets pequeños;
- bundle adjustment final;
- evaluación offline.

#### Incremental

Se incorporan factores y variables a medida que llegan.

GTSAM proporciona:

```text
iSAM2
```

iSAM2 utiliza estructuras adicionales no explicadas todavía en detalle:

- eliminación de variables;
- factor graphs gaussianos;
- Bayes nets;
- Bayes trees;
- relinearización parcial;
- actualización incremental.

---

### 7.1.15. g2o

[g2o](https://github.com/RainerKuemmerle/g2o) es un framework C++ para optimizar funciones de error no lineales representadas mediante grafos.

Su modelo principal es:

```text
Vertex:
variable

Edge:
restricción

Measurement:
medición

Information:
matriz de información

RobustKernel:
pérdida robusta

OptimizationAlgorithm:
método no lineal

LinearSolver:
solver del sistema lineal
```

g2o resulta especialmente natural para:

- pose graph SLAM;
- bundle adjustment;
- problemas con tipos de vértices y aristas bien definidos;
- integración C++ de alto rendimiento.

---

### 7.1.16. Métodos de las hojas utilizados por g2o

g2o utiliza directamente conceptos ya explicados.

| Método o concepto | Uso |
|---|---|
| Grafo de restricciones | Vértices y aristas |
| Variables | Clases derivadas de vértices |
| Mediciones | Datos almacenados en aristas |
| Predicciones | Función de error de la arista |
| Residuos | `_error` |
| Covarianza e información | Matriz de información |
| Jacobianos | Linealización de la arista |
| Gauss-Newton | Algoritmo disponible |
| Levenberg-Marquardt | Algoritmo disponible |
| Estructura dispersa | Solvers por bloques |
| Loop closure | Arista pose-pose no consecutiva |
| Pose-landmark | Arista entre tipos distintos |
| Robust kernels | Huber y otros kernels |
| Gauge | Vértice fijado o prior |

Conceptos adicionales:

- jerarquía de tipos C++;
- *factory* de tipos;
- lectura y escritura de formato `.g2o`;
- selección de solver lineal;
- CHOLMOD, CSparse o Eigen;
- ordenación de variables;
- bloques de tamaño fijo o dinámico;
- visor opcional;
- plugins.

---

### 7.1.17. Ventajas y desventajas de g2o

#### Ventajas

- API construida alrededor de vértices y aristas;
- muy apropiada para pose graph;
- alta eficiencia en C++;
- tipos de SLAM ya disponibles;
- kernels robustos;
- varios solvers lineales;
- formato `.g2o` ampliamente utilizado;
- fácil visualizar la topología del problema;
- permite tipos personalizados.

#### Desventajas

- instalación más compleja que una librería Python;
- requiere CMake y toolchain C++;
- la configuración del solver puede intimidar al principio;
- las bindings de Python no son el camino principal del repositorio;
- algunas opciones arrastran dependencias y consideraciones de licencia;
- la gestión de memoria y API ha cambiado entre versiones;
- depurar tipos personalizados exige comprender plantillas y herencia;
- no proporciona por sí solo tracking, sensores o asociación de datos.

#### Recomendación

```text
muy adecuado:
pose graph C++
aprendizaje de una API explícita de grafos

menos adecuado:
primera práctica de Python
sistema SLAM completo listo para sensor
```

---

### 7.1.18. GTSAM

[GTSAM](https://gtsam.org/) es una librería C++ con bindings de Python orientada a inferencia y optimización mediante grafos de factores.

Su modelo principal es:

```text
NonlinearFactorGraph:
colección de factores

Values:
asignación de variables

Key:
identificador de variable

NoiseModel:
incertidumbre

Factor:
relación probabilística

Optimizer:
algoritmo batch o incremental
```

GTSAM resulta especialmente útil para:

- sensor fusion;
- pose graph;
- landmarks;
- IMU;
- bundle adjustment;
- estimación incremental;
- problemas probabilísticos estructurados.

---

### 7.1.19. Métodos de las hojas utilizados por GTSAM

| Método o concepto | Uso |
|---|---|
| Factor graph | `NonlinearFactorGraph` |
| Prior | `PriorFactor` |
| Odometría y loop closure | `BetweenFactor` |
| Pose-landmark | Factores bearing/range o proyección |
| Covarianza | `noiseModel` |
| Información | Implícita en el modelo de ruido |
| Gauss-Newton | `GaussNewtonOptimizer` |
| Levenberg-Marquardt | `LevenbergMarquardtOptimizer` |
| Dogleg | `DoglegOptimizer` |
| Robustez | Modelos robustos |
| Manifolds | Tipos `Pose2`, `Pose3`, rotaciones |
| Gauge | Prior |
| Jacobianos | Factores analíticos, expresiones o numéricos |
| Multi-robot | Claves y factores entre robots |

Conceptos adicionales importantes:

- eliminación de variables;
- grafo gaussiano linealizado;
- Bayes net;
- Bayes tree;
- iSAM2;
- relinearización parcial;
- ordenación;
- marginales;
- smoothing;
- fixed-lag smoothing;
- preintegración de IMU;
- factores inteligentes de visión;
- expresiones y autodiferenciación por bloques.

---

### 7.1.20. Ventajas y desventajas de GTSAM

#### Ventajas

- semántica clara de grafo de factores;
- bindings de Python accesibles;
- tipos geométricos bien definidos;
- optimización batch e incremental;
- iSAM2;
- modelos de ruido expresivos;
- factores de robótica ya disponibles;
- cálculo de marginales;
- gran valor docente para conectar probabilidad y grafos;
- adecuada para sensor fusion.

#### Desventajas

- curva de aprendizaje mayor que SciPy;
- obliga a aprender claves, tipos y convenciones;
- los factores personalizados avanzados son más difíciles;
- la instalación desde fuente es más pesada que `pip`;
- algunas funciones y bindings no tienen la misma comodidad que C++;
- iSAM2 requiere conceptos adicionales;
- no proporciona un front-end de SLAM completo;
- la elección de ordenación y parámetros puede afectar al rendimiento.

#### Recomendación

```text
muy adecuado:
primer factor graph real en Python
sensor fusion
SLAM incremental
TFG con backend propio

menos adecuado:
usuario que solo necesita ajustar una función pequeña
```

---

### 7.1.21. Ceres Solver

[Ceres Solver](https://ceres-solver.readthedocs.io/) es una librería C++ para mínimos cuadrados no lineales.

No exige representar el problema como un grafo explícito.

Utiliza:

```text
ParameterBlock:
variable o bloque de variables

ResidualBlock:
residuo que conecta parámetros

CostFunction:
modelo del residuo y derivadas

LossFunction:
kernel robusto

Manifold:
geometría local del parámetro

Solver:
algoritmo y solver lineal
```

El grafo existe de forma implícita porque cada bloque residual depende de ciertos bloques de parámetros.

---

### 7.1.22. Métodos de las hojas utilizados por Ceres

| Método o concepto | Uso |
|---|---|
| Variables | Parameter blocks |
| Factores | Residual blocks |
| Mediciones | Datos capturados por el functor |
| Residuos | Salida de `CostFunction` |
| Covarianza | Blanqueado dentro del residuo |
| Jacobianos | Analíticos, numéricos o automáticos |
| Levenberg-Marquardt | Trust region |
| Dogleg | Trust region |
| Funciones robustas | `LossFunction` |
| Manifolds | `Manifold`, quaternion y productos |
| Gauge | Bloque constante o prior |
| Estructura dispersa | Solvers sparse |
| Bundle adjustment | Solvers Schur |
| Pose graph | Ejemplos oficiales 2D y 3D |

Conceptos adicionales:

- diferenciación automática con `Jet`;
- trust region;
- line search para otros problemas;
- límites inferiores y superiores;
- complementos de Schur;
- solvers densos, dispersos e iterativos;
- callbacks;
- paralelización;
- selección de backend de álgebra lineal;
- covarianza;
- manifolds definidos por `Plus` y `Minus`.

---

### 7.1.23. Ventajas y desventajas de Ceres

#### Ventajas

- gran flexibilidad;
- diferenciación automática muy potente;
- robust losses;
- manifolds;
- varios solvers no lineales;
- varios solvers lineales;
- excelente para bundle adjustment;
- permite explotar Schur;
- buena documentación;
- adecuado para problemas no estándar;
- permite mezclar derivadas analíticas, automáticas y numéricas.

#### Desventajas

- no existe una clase de pose graph de alto nivel;
- el usuario gestiona identificadores y conectividad;
- el usuario debe blanquear correctamente los residuos;
- requiere C++ y CMake;
- las plantillas pueden producir errores de compilación largos;
- elegir solver lineal requiere comprender la estructura;
- no incluye asociación de datos ni front-end;
- el gauge debe controlarse explícitamente;
- no resuelve restricciones generales de igualdad;
- solo ofrece límites simples para restricciones de caja.

#### Recomendación

```text
muy adecuado:
bundle adjustment
residuos personalizados
autodiferenciación
problemas de investigación en C++

menos adecuado:
primera aproximación a un grafo explícito
```

---

### 7.1.24. SciPy

[SciPy](https://docs.scipy.org/doc/scipy/reference/optimize.html) proporciona optimización numérica general en Python.

La función más útil para esta wiki es:

```python
scipy.optimize.least_squares
```

El usuario define:

```text
vector de estado x

función residual f(x)

Jacobiano opcional

límites opcionales

pérdida robusta opcional

patrón de dispersidad opcional
```

SciPy no sabe que una parte del vector es una pose y otra un landmark.

Esa semántica pertenece al código del usuario.

---

### 7.1.25. Métodos de las hojas utilizados por SciPy

| Método o concepto | Uso |
|---|---|
| Estado global | Array NumPy |
| Factores | Segmentos del vector residual |
| Residuos | Función Python |
| Jacobianos | Analíticos o diferencias finitas |
| Robustez | `loss` |
| Bounds | `bounds` |
| Levenberg-Marquardt | `method="lm"` con restricciones de API |
| Trust Region Reflective | `method="trf"` |
| Dogbox | `method="dogbox"` |
| Estructura dispersa | `jac_sparsity` |
| Gauge | Eliminar variables o añadir prior |
| Covarianza | Blanquear manualmente |

Conceptos adicionales:

- optimización con límites;
- métodos generales de minimización;
- root finding;
- programación lineal;
- optimización global;
- aproximación numérica de derivadas;
- operadores dispersos.

---

### 7.1.26. Ventajas y desventajas de SciPy

#### Ventajas

- instalación muy sencilla;
- Python y NumPy;
- ideal para ejercicios;
- inspección fácil de vectores y matrices;
- permite comparar implementación propia y solver;
- pérdidas robustas integradas;
- soporte para límites;
- permite indicar dispersidad;
- excelente para prototipos pequeños;
- fácil integración con Matplotlib y NetworkX.

#### Desventajas

- no representa grafos explícitamente;
- no incluye tipos $SE(2)$ o $SE(3)$;
- no incluye factores de SLAM;
- no incluye optimización incremental tipo iSAM2;
- la organización del estado depende del usuario;
- es fácil cometer errores de índices;
- el gauge no se detecta semánticamente;
- diferencias finitas pueden ser lentas;
- no es la opción principal para un SLAM en tiempo real grande;
- la estructura por bloques no queda tan clara.

#### Recomendación

```text
primera herramienta obligatoria:
sí

motivo:
permite conectar directamente
las ecuaciones de la wiki con un solver real
sin introducir una toolchain C++ compleja
```

---

### 7.1.27. ORB-SLAM3

[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) es un sistema completo de SLAM visual, visual-inercial y multi-mapa.

No es una librería genérica de optimización.

Incluye:

- tracking;
- extracción de características ORB;
- inicialización;
- mapa local;
- keyframes;
- landmarks visuales;
- place recognition;
- loop closing;
- bundle adjustment;
- pose graph;
- mapas múltiples;
- fusión de mapas;
- soporte visual-inercial;
- visor.

El repositorio incluye versiones modificadas de:

```text
DBoW2:
place recognition

g2o:
optimización no lineal
```

---

### 7.1.28. Métodos de las hojas utilizados por ORB-SLAM3

| Método o concepto | Uso |
|---|---|
| Poses | Keyframes |
| Landmarks | MapPoints |
| Observación pose-landmark | Reproyección |
| Bundle adjustment | Optimización de poses y puntos |
| Jacobianos | Back-end g2o |
| Loop closure | Detección y corrección |
| Asociación de datos | Matching de ORB |
| Robustez | Rechazo y kernels internos |
| Pose graph | Corrección global |
| Multi-robot o multi-map | Atlas y fusión de mapas |
| Gauge | Fijación de keyframes o referencias |
| Incertidumbre | Modelos internos y escalas por pirámide |

Conceptos adicionales no desarrollados todavía en detalle:

- detector y descriptor ORB;
- pirámides de imagen;
- Bag of Words;
- árbol de vocabulario;
- grafo de covisibilidad;
- essential graph;
- spanning tree;
- keyframe culling;
- local mapping;
- arquitectura multihilo;
- Atlas;
- inertial initialization;
- preintegración de IMU;
- scale observability;
- relocalización.

---

### 7.1.29. Ventajas y desventajas de ORB-SLAM3

#### Ventajas

- sistema visual completo;
- modos monocular, estéreo, RGB-D e inercial;
- implementación de referencia académica;
- bundle adjustment y loop closure integrados;
- fusión de mapas;
- ejemplos con datasets;
- permite estudiar una arquitectura real;
- resultados de trayectoria exportables.

#### Desventajas

- no es un optimizador genérico;
- instalación y compilación más complejas;
- requiere calibración correcta;
- sensible a textura, iluminación y movimiento;
- configuración específica del sensor;
- la documentación de instalación oficial se apoya en plataformas antiguas;
- la integración ROS oficial está orientada a ROS1;
- migrar a ROS2 requiere trabajo adicional o wrappers externos;
- licencia GPLv3;
- modificar el back-end exige conocer gran parte del sistema;
- difícil aislar un único concepto para una primera práctica.

#### Recomendación

```text
adecuado:
demo avanzada
TFG de SLAM visual
análisis de una arquitectura completa

no adecuado:
primer ejemplo de mínimos cuadrados
```

---

### 7.1.30. Cartographer

[Cartographer](https://github.com/cartographer-project/cartographer) es un sistema de SLAM 2D y 3D orientado principalmente a sensores de rango.

Su arquitectura combina:

```text
local SLAM

scan matching

submapas

detección de restricciones

pose graph

optimización global
```

El optimizador utiliza Ceres.

La configuración incluye pesos y parámetros para:

- odometría;
- IMU;
- poses locales;
- cierres de bucle;
- Huber;
- scan matching;
- submapas;
- filtros de puntos.

Debe tenerse en cuenta una situación actual importante:

```text
repositorio central de Cartographer:
sin desarrollo activo

integración ROS2:
mantenida en un fork separado
con capacidad limitada respecto al desarrollo original
```

---

### 7.1.31. Métodos de las hojas utilizados por Cartographer

| Método o concepto | Uso |
|---|---|
| Poses | Trajectory nodes |
| Submapas | Variables y mapas locales |
| Odometría | Restricciones consecutivas |
| IMU | Factores de aceleración y rotación |
| Loop closure | Restricciones nodo-submapa |
| Scan matching | Predicción geométrica |
| Mínimos cuadrados | Ceres |
| Robustez | Escala Huber |
| Información | Pesos de traslación y rotación |
| Pose graph | Optimización global |
| Multi-trajectory | Varias trayectorias |
| Gauge | Marco de trayectoria o fixed frame |

Conceptos adicionales:

- submapas;
- voxel filtering;
- real-time correlative scan matching;
- fast correlative scan matching;
- branch and bound;
- motion filters;
- trajectory builders;
- sensor collator;
- fixed-frame poses;
- gravity alignment;
- configuración mediante Lua;
- nodo-submapa en lugar de pose-pose puro.

---

### 7.1.32. Ventajas y desventajas de Cartographer

#### Ventajas

- sistema completo para LiDAR 2D y 3D;
- submapas;
- scan matching local y global;
- pose graph integrado;
- uso de Ceres;
- soporte de IMU y odometría;
- configuración detallada;
- integración ROS2 disponible mediante fork;
- útil para comprender SLAM basado en rango.

#### Desventajas

- gran cantidad de parámetros;
- instalación más compleja que una práctica Python;
- el repositorio central no recibe desarrollo activo;
- documentación distribuida entre proyecto central y fork ROS;
- depuración difícil;
- exige entender frames y sincronización;
- tuning específico para sensor y entorno;
- no está orientado a visión basada en características;
- no es una librería de optimización reutilizable de alto nivel;
- una primera práctica puede ocultar demasiados detalles.

#### Recomendación

```text
adecuado:
demo de LiDAR
submapas
ROS2 con configuración controlada

precaución:
mantenimiento del core
compatibilidad exacta con la distribución ROS
```

---

### 7.1.33. RTAB-Map

[RTAB-Map](https://introlab.github.io/rtabmap/) es un sistema de SLAM y mapeo basado originalmente en reconocimiento de lugares por apariencia.

Actualmente integra múltiples modalidades y herramientas:

- RGB-D;
- estéreo;
- LiDAR;
- odometría visual;
- odometría de nubes;
- loop closures;
- mapas de ocupación;
- nubes de puntos;
- landmarks;
- sesiones múltiples;
- persistencia en base de datos;
- ROS y ROS2;
- distintos backends de optimización.

Su nombre procede de:

```text
Real-Time Appearance-Based Mapping
```

---

### 7.1.34. Métodos de las hojas utilizados por RTAB-Map

| Método o concepto | Uso |
|---|---|
| Grafo de poses | Nodos y links |
| Odometría | Enlaces vecinos |
| Loop closure | Enlaces globales |
| Asociación de datos | Place recognition |
| Verificación geométrica | Registro visual o geométrico |
| Funciones robustas | Optimización robusta configurable |
| g2o, GTSAM o Ceres | Backends disponibles según compilación |
| Landmarks | Marcadores y observaciones |
| Fusión de mapas | Sesiones y mapas |
| Covarianzas | Links y odometría |
| Multi-map | Bases de datos y map IDs |
| ROS2 | Paquetes mantenidos |

Conceptos adicionales:

- memoria a corto plazo;
- memoria de trabajo;
- memoria a largo plazo;
- rehearsal;
- recuperación de lugares;
- filtro bayesiano para loop closure;
- base de datos;
- proximidad por tiempo o espacio;
- múltiples estrategias de registro;
- múltiples estrategias de odometría;
- reducción de grafo;
- mapas densos;
- gestión de sesiones;
- parámetros muy numerosos.

---

### 7.1.35. Ventajas y desventajas de RTAB-Map

#### Ventajas

- sistema completo y muy configurable;
- buen soporte de RGB-D;
- integración ROS2 mantenida;
- GUI y herramientas de inspección;
- base de datos persistente;
- loop closure por apariencia;
- fusión de sesiones;
- diferentes backends de optimización;
- diferentes fuentes de odometría;
- exportación de mapas;
- útil para prototipos con sensores reales.

#### Desventajas

- gran número de parámetros;
- arquitectura extensa;
- puede resultar difícil saber qué backend está activo;
- el resultado depende de sincronización y calibración;
- el consumo de memoria y base de datos debe gestionarse;
- más difícil aislar una ecuación concreta;
- compilar todas las opciones añade dependencias;
- la GUI puede ocultar decisiones internas;
- requiere elegir cuidadosamente topics y frames en ROS2;
- un mal loop closure puede afectar a una sesión completa.

#### Recomendación

```text
adecuado:
RGB-D
ROS2
mapeo práctico
sesiones múltiples
demo con GUI

menos adecuado:
primera derivación de Jacobianos
```

---

### 7.1.36. Comparación general

| Herramienta | Tipo | Lenguaje principal | Grafo explícito | Incremental | Autodiff | Sistema completo | Dificultad inicial |
|---|---|---|:---:|:---:|:---:|:---:|---|
| SciPy | Optimizador general | Python | No | No | No | No | Baja |
| g2o | Optimizador de grafos | C++ | Sí | Limitado según módulo | Parcial/avanzado | No | Media-alta |
| GTSAM | Grafo de factores | C++/Python | Sí | Sí, iSAM2 | Expresiones y factores | No | Media |
| Ceres | Mínimos cuadrados | C++ | Implícito | No como iSAM2 | Sí | No | Alta |
| ORB-SLAM3 | SLAM visual | C++ | Interno | Sistema online | Interno/g2o | Sí | Alta |
| Cartographer | SLAM LiDAR | C++/ROS | Interno | Sistema online | Ceres | Sí | Alta |
| RTAB-Map | SLAM multimodal | C++/ROS | Interno | Sistema online | Depende del backend | Sí | Media-alta |

---

### 7.1.37. Elección según el objetivo

| Objetivo | Herramienta recomendada |
|---|---|
| Aprender residuos y Jacobianos | Implementación propia + SciPy |
| Primer pose graph con API real | GTSAM Python |
| Pose graph C++ explícito | g2o |
| Residuo personalizado y autodiff | Ceres |
| Bundle adjustment | Ceres o GTSAM |
| Optimización incremental | GTSAM iSAM2 |
| SLAM visual completo | ORB-SLAM3 |
| SLAM LiDAR con submapas | Cartographer |
| RGB-D y ROS2 | RTAB-Map |
| Comparar backends | RTAB-Map o scripts propios |
| TFG centrado en teoría | SciPy + GTSAM |
| TFG centrado en sistema | ORB-SLAM3, Cartographer o RTAB-Map |

Una ruta equilibrada es:

```text
1. implementación propia

2. SciPy

3. GTSAM

4. Ceres o g2o

5. sistema completo
```

---

### 7.1.38. Recomendación para un TFG

Para un TFG no conviene instalar siete herramientas y realizar una comparación superficial.

Es preferible definir una pregunta concreta.

Ejemplos:

```text
comparar Gauss-Newton y Levenberg-Marquardt
en un pose graph 2D

comparar SciPy y GTSAM
sobre el mismo dataset

estudiar funciones robustas
ante loop closures falsos

integrar RTAB-Map en ROS2
con una cámara RGB-D

evaluar Cartographer
en un entorno simulado de Gazebo

analizar el back-end de ORB-SLAM3
en secuencias con pérdida de tracking
```

Una estructura recomendable es:

```text
modelo matemático

implementación de referencia

herramienta seleccionada

dataset

métricas

experimentos

análisis de errores

reproducibilidad
```

---

### 7.1.39. ROS2, OpenCV, TF2 y Gazebo

Estas herramientas no realizan todas la misma función.

#### ROS2

Se encarga de:

- comunicación;
- nodos;
- topics;
- servicios;
- acciones;
- parámetros;
- grabación de rosbag;
- ejecución distribuida.

#### TF2

Gestiona transformaciones entre marcos:

```text
map

odom

base_link

camera_link

lidar_link
```

#### OpenCV

Se utiliza en el front-end visual:

- lectura de imágenes;
- calibración;
- keypoints;
- descriptores;
- matching;
- geometría epipolar;
- PnP;
- RANSAC.

#### Gazebo

Permite simular:

- movimiento del robot;
- cámaras;
- LiDAR;
- IMU;
- odometría;
- ruido;
- escenarios repetibles.

La conexión es:

```mermaid
flowchart LR
    Z["Gazebo"]
    ROS["ROS2 topics"]
    CV["OpenCV<br/>front-end visual"]
    TF["TF2<br/>marcos"]
    SLAM["SLAM"]
    OPT["Optimizador"]
    RVIZ["RViz2"]

    Z --> ROS
    ROS --> CV
    ROS --> SLAM
    TF --> SLAM
    CV --> SLAM
    SLAM --> OPT
    OPT --> ROS
    ROS --> RVIZ
```

---

### 7.1.40. Reproducibilidad

Cada experimento debe registrar:

```text
sistema operativo

arquitectura

compilador

versión de CMake

versión de Python

versión de la librería

commit de Git

opciones de compilación

dependencias

dataset

parámetros

semilla aleatoria

comando de ejecución
```

Para Python:

```text
requirements.txt

pyproject.toml

uv.lock, poetry.lock o equivalente

entorno virtual
```

Para C++:

```text
CMakeLists.txt

commit o tag

toolchain

opciones CMake

Dockerfile opcional
```

---

### 7.1.41. Datasets y métricas

Una comparación debe utilizar el mismo problema.

Posibles fuentes:

- datasets sintéticos;
- archivos `.g2o`;
- KITTI;
- EuRoC;
- TUM RGB-D;
- rosbag propio;
- simulación de Gazebo.

Métricas:

```text
coste inicial y final

iteraciones

tiempo

memoria

RMSE de posición

RMSE angular

ATE

RPE

precision de loop closures

recall de loop closures

número de variables

número de factores

densidad del Jacobiano

peso de outliers
```

---

### 7.1.42. Dependencias y aislamiento

No conviene instalar todas las herramientas directamente sobre el sistema principal.

Opciones:

#### Entorno virtual de Python

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
```

#### Contenedor

Un contenedor puede fijar:

- Ubuntu;
- compilador;
- CMake;
- dependencias;
- ROS2;
- datasets montados.

#### Workspace de ROS2

```text
workspace/
├── src/
├── build/
├── install/
└── log/
```

#### Build C++ fuera del árbol

```text
proyecto/
├── CMakeLists.txt
├── src/
├── include/
└── build/
```

---

### 7.1.43. Ruta de aprendizaje recomendada

#### Nivel 1: SciPy

Objetivo:

```text
reutilizar los residuos ya implementados
```

#### Nivel 2: GTSAM Python

Objetivo:

```text
traducir poses y aristas a factores
```

#### Nivel 3: g2o o Ceres

Objetivo:

```text
comprender una toolchain C++
y la estructura dispersa real
```

#### Nivel 4: sistema completo

Objetivo:

```text
conectar sensores, front-end,
back-end, visualización y evaluación
```

#### Nivel 5: proyecto final

Objetivo:

```text
formular una hipótesis
y evaluarla experimentalmente
```

---

### 7.1.44. Errores comunes

#### Instalar antes de definir el objetivo

Se acumulan dependencias sin una pregunta de investigación.

#### Confundir optimizador y SLAM

Una librería numérica no proporciona tracking.

#### Comparar APIs en lugar de resultados

La evaluación debe usar el mismo problema y las mismas métricas.

#### No fijar versiones

El experimento deja de ser reproducible.

#### Copiar comandos antiguos

Los paquetes y compiladores cambian.

#### Mezclar ROS1 y ROS2

Los launch files, paquetes y herramientas no son intercambiables directamente.

#### Ignorar la licencia

Puede afectar a distribución y uso comercial.

#### No fijar el gauge

El sistema queda singular.

#### Usar covarianzas distintas en cada herramienta

La comparación deja de ser justa.

#### Usar diferentes inicializaciones

El resultado mezcla calidad del solver y calidad del punto inicial.

#### No normalizar ángulos

Aparecen discontinuidades.

#### No utilizar manifolds en 3D

Las rotaciones pueden abandonar su espacio válido.

#### Utilizar diferencias finitas sin comprobarlas

Los Jacobianos pueden ser imprecisos.

#### No verificar Jacobianos

Conviene comparar analítico, automático y numérico.

#### Elegir un solver lineal sin considerar la estructura

Se desperdicia memoria y tiempo.

#### No explotar Schur en bundle adjustment

El problema puede ser mucho más lento.

#### Activar kernels robustos sin ajustar escala

Los inliers pueden perder peso.

#### Confiar en robustez para corregir asociaciones

El factor falso sigue siendo falso.

#### No verificar loop closures

Una única arista puede deformar el mapa.

#### No distinguir frame de sensor y base

Las mediciones quedan mal transformadas.

#### No sincronizar sensores

Se crean residuos sistemáticos.

#### Usar un sistema completo para enseñar una sola ecuación

La arquitectura oculta el concepto.

#### Modificar ORB-SLAM3 antes de reproducir un ejemplo oficial

La depuración se vuelve innecesariamente difícil.

#### Elegir Cartographer sin revisar su estado de mantenimiento

El core y la integración ROS2 tienen ciclos diferentes.

#### Ejecutar RTAB-Map sin registrar parámetros

La configuración no puede reproducirse.

#### Medir solo el coste

Un coste bajo no garantiza una trayectoria correcta.

#### No guardar trayectorias

No puede calcularse ATE o RPE.

#### No separar front-end y back-end

No se sabe de dónde procede el error.

#### Comparar Python y C++ solo por tiempo total

Deben separarse carga, construcción y optimización.

#### No utilizar un entorno limpio

Las dependencias del sistema contaminan la prueba.

#### No comprobar el commit exacto

El nombre de una versión puede no identificar cambios locales.

---

### 7.1.45. Código, instalación y ejemplos mínimos

Los scripts completos y validados se realizarán más adelante.

```text
<36_scipy_pose_graph.py>:
se hará más adelante cuando se cree el código del apartado.

<37_gtsam_pose_graph.py>:
se hará más adelante cuando se cree el código del apartado.

<38_g2o_pose_graph.cpp>:
se hará más adelante cuando se cree el código del apartado.

<39_ceres_pose_graph.cpp>:
se hará más adelante cuando se cree el código del apartado.

<40_orb_slam3_demo.sh>:
se hará más adelante cuando se prepare el entorno del sistema completo.

<41_cartographer_demo.sh>:
se hará más adelante cuando se prepare el workspace de ROS2.

<42_rtabmap_demo.sh>:
se hará más adelante cuando se prepare el workspace de ROS2.
```

Los siguientes fragmentos son ejemplos documentales mínimos.

No sustituyen a los futuros scripts reproducibles del repositorio.

Las instrucciones oficiales deben revisarse antes de instalar, especialmente en sistemas operativos o distribuciones ROS diferentes.

---

#### 7.1.45.1. Entorno mínimo para SciPy

Instalación:

```bash
python3 -m venv .venv
source .venv/bin/activate

python -m pip install --upgrade pip
python -m pip install numpy scipy matplotlib networkx
```

Ejemplo de una cadena 1D con un prior y odometrías:

```python
import numpy as np
from scipy.optimize import least_squares


MEDICIONES = np.array([1.0, 1.0, 1.0])
SIGMA_PRIOR = 0.05
SIGMA_ODOM = 0.10


def residuos(variables):
    # x0 queda fijada en cero para eliminar el gauge.
    # variables contiene [x1, x2, x3].
    x = np.concatenate(([0.0], np.asarray(variables, dtype=float)))

    r = []
    r.append((x[0] - 0.0) / SIGMA_PRIOR)

    for i, z in enumerate(MEDICIONES):
        prediccion = x[i + 1] - x[i]
        r.append((prediccion - z) / SIGMA_ODOM)

    return np.asarray(r, dtype=float)


x0 = np.array([0.8, 2.2, 2.7])

resultado = least_squares(
    residuos,
    x0,
    method="trf",
    loss="huber",
    f_scale=1.0,
)

print(resultado.x)
print(resultado.cost)
```

Este ejemplo utiliza:

```text
estado global

prior

mediciones relativas

residuos normalizados

gauge fijado

mínimos cuadrados robustos
```

Para un pose graph 2D real deben añadirse:

- composición en $SE(2)$;
- normalización angular;
- bloques de tres variables;
- Jacobiano;
- patrón disperso;
- métricas;
- visualización.

Documentación oficial:

- [SciPy optimize](https://docs.scipy.org/doc/scipy/reference/optimize.html)
- [SciPy least_squares](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html)

---

#### 7.1.45.2. Entorno mínimo para GTSAM

La forma más sencilla de probar GTSAM en Python es:

```bash
python3 -m venv .venv
source .venv/bin/activate

python -m pip install --upgrade pip
python -m pip install gtsam numpy matplotlib
```

La documentación oficial también permite compilar desde fuente:

```bash
git clone https://github.com/borglab/gtsam.git
cd gtsam

cmake -S . -B build
cmake --build build --target check
cmake --build build --target install
```

Ejemplo mínimo en Python:

```python
import gtsam
from gtsam.symbol_shorthand import X


grafo = gtsam.NonlinearFactorGraph()

ruido_prior = gtsam.noiseModel.Diagonal.Sigmas(
    gtsam.Point3(0.05, 0.05, 0.02)
)
ruido_odom = gtsam.noiseModel.Diagonal.Sigmas(
    gtsam.Point3(0.10, 0.10, 0.05)
)

grafo.add(
    gtsam.PriorFactorPose2(
        X(0),
        gtsam.Pose2(0.0, 0.0, 0.0),
        ruido_prior,
    )
)

medicion = gtsam.Pose2(1.0, 0.0, 0.0)

grafo.add(gtsam.BetweenFactorPose2(X(0), X(1), medicion, ruido_odom))
grafo.add(gtsam.BetweenFactorPose2(X(1), X(2), medicion, ruido_odom))

inicial = gtsam.Values()
inicial.insert(X(0), gtsam.Pose2(0.0, 0.0, 0.0))
inicial.insert(X(1), gtsam.Pose2(0.8, 0.1, 0.04))
inicial.insert(X(2), gtsam.Pose2(2.2, -0.1, -0.03))

optimizador = gtsam.LevenbergMarquardtOptimizer(grafo, inicial)
resultado = optimizador.optimize()

for i in range(3):
    print(X(i), resultado.atPose2(X(i)))
```

Para un kernel robusto:

```python
base = gtsam.noiseModel.Diagonal.Sigmas(
    gtsam.Point3(0.10, 0.10, 0.05)
)

huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
robusto = gtsam.noiseModel.Robust.Create(huber, base)
```

Para optimización incremental se utilizará:

```python
isam = gtsam.ISAM2()
isam.update(nuevos_factores, nuevos_valores)
estimacion = isam.calculateEstimate()
```

Documentación oficial:

- [GTSAM Get Started](https://gtsam.org/get_started/)
- [Tutorial de factor graphs](https://gtsam.org/tutorials/intro.html)
- [Documentación de iSAM2](https://gtsam.org/doxygen/a04947.html)

---

#### 7.1.45.3. Entorno mínimo para g2o

Dependencias básicas en Ubuntu o Debian:

```bash
sudo apt update
sudo apt install \
    build-essential \
    cmake \
    git \
    libeigen3-dev
```

Dependencias opcionales habituales:

```bash
sudo apt install \
    libspdlog-dev \
    libsuitesparse-dev \
    qtdeclarative5-dev \
    qt5-qmake \
    libqglviewer-dev-qt5
```

Compilación:

```bash
git clone https://github.com/RainerKuemmerle/g2o.git
cd g2o

cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DG2O_BUILD_APPS=ON \
    -DG2O_BUILD_EXAMPLES=ON

cmake --build build -j
```

Instalación opcional:

```bash
sudo cmake --install build
```

Esqueleto C++ orientativo:

```cpp
#include <memory>

#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/slam2d/types_slam2d.h>


int main() {
    g2o::SparseOptimizer optimizer;

    using BlockSolver =
        g2o::BlockSolver<g2o::BlockSolverTraits<-1, -1>>;
    using LinearSolver =
        g2o::LinearSolverEigen<BlockSolver::PoseMatrixType>;

    auto linear_solver = std::make_unique<LinearSolver>();
    auto block_solver =
        std::make_unique<BlockSolver>(std::move(linear_solver));

    optimizer.setAlgorithm(
        new g2o::OptimizationAlgorithmLevenberg(
            std::move(block_solver)
        )
    );

    auto* x0 = new g2o::VertexSE2();
    x0->setId(0);
    x0->setEstimate(g2o::SE2(0.0, 0.0, 0.0));
    x0->setFixed(true);
    optimizer.addVertex(x0);

    auto* x1 = new g2o::VertexSE2();
    x1->setId(1);
    x1->setEstimate(g2o::SE2(0.8, 0.1, 0.03));
    optimizer.addVertex(x1);

    auto* edge = new g2o::EdgeSE2();
    edge->setVertex(0, x0);
    edge->setVertex(1, x1);
    edge->setMeasurement(g2o::SE2(1.0, 0.0, 0.0));
    edge->setInformation(Eigen::Matrix3d::Identity());

    auto* huber = new g2o::RobustKernelHuber();
    huber->setDelta(1.0);
    edge->setRobustKernel(huber);

    optimizer.addEdge(edge);

    optimizer.initializeOptimization();
    optimizer.optimize(20);
}
```

Este fragmento muestra:

```text
vértices

arista pose-pose

medición

información

gauge

Huber

Levenberg-Marquardt
```

Los nombres de includes y solvers deben comprobarse contra la versión concreta.

Documentación oficial:

- [Repositorio oficial de g2o](https://github.com/RainerKuemmerle/g2o)
- [Documento de arquitectura incluido en g2o](https://github.com/RainerKuemmerle/g2o/tree/master/doc)

---

#### 7.1.45.4. Entorno mínimo para Ceres Solver

Ceres requiere una toolchain C++ moderna.

Dependencias habituales en Ubuntu:

```bash
sudo apt update
sudo apt install \
    build-essential \
    cmake \
    git \
    libeigen3-dev \
    libgoogle-glog-dev \
    libgflags-dev \
    libatlas-base-dev \
    libsuitesparse-dev
```

Clonado y compilación:

```bash
git clone --recurse-submodules \
    https://github.com/ceres-solver/ceres-solver.git

cd ceres-solver

cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=ON

cmake --build build -j
ctest --test-dir build
sudo cmake --install build
```

`CMakeLists.txt` mínimo:

```cmake
cmake_minimum_required(VERSION 3.16)
project(ceres_pose_graph LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Ceres REQUIRED)

add_executable(ceres_pose_graph main.cpp)
target_link_libraries(ceres_pose_graph PRIVATE Ceres::ceres)
```

Residuo relativo 2D orientativo:

```cpp
#include <ceres/ceres.h>


struct RelativePose2D {
    RelativePose2D(
        double dx,
        double dy,
        double dtheta,
        double sx,
        double sy,
        double stheta
    )
        : dx_(dx),
          dy_(dy),
          dtheta_(dtheta),
          sx_(sx),
          sy_(sy),
          stheta_(stheta) {}

    template <typename T>
    bool operator()(
        const T* const pose_i,
        const T* const pose_j,
        T* residuals
    ) const {
        const T c = ceres::cos(pose_i[2]);
        const T s = ceres::sin(pose_i[2]);

        const T wx = pose_j[0] - pose_i[0];
        const T wy = pose_j[1] - pose_i[1];

        const T pred_x =  c * wx + s * wy;
        const T pred_y = -s * wx + c * wy;
        const T pred_theta = pose_j[2] - pose_i[2];

        residuals[0] = (pred_x - T(dx_)) / T(sx_);
        residuals[1] = (pred_y - T(dy_)) / T(sy_);

        const T angle_error = pred_theta - T(dtheta_);
        residuals[2] =
            ceres::atan2(ceres::sin(angle_error),
                         ceres::cos(angle_error))
            / T(stheta_);

        return true;
    }

    double dx_;
    double dy_;
    double dtheta_;
    double sx_;
    double sy_;
    double stheta_;
};
```

Creación del bloque residual:

```cpp
double pose_i[3] = {0.0, 0.0, 0.0};
double pose_j[3] = {0.8, 0.1, 0.03};

ceres::Problem problem;

auto* cost =
    new ceres::AutoDiffCostFunction<RelativePose2D, 3, 3, 3>(
        new RelativePose2D(
            1.0,
            0.0,
            0.0,
            0.10,
            0.10,
            0.05
        )
    );

problem.AddResidualBlock(
    cost,
    new ceres::HuberLoss(1.0),
    pose_i,
    pose_j
);

problem.SetParameterBlockConstant(pose_i);

ceres::Solver::Options options;
options.minimizer_progress_to_stdout = true;
options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;

ceres::Solver::Summary summary;
ceres::Solve(options, &problem, &summary);
```

En un pose graph completo deben añadirse:

- un bloque por pose;
- un residual por arista;
- un manifold angular o de $SE(2)$;
- una estrategia de almacenamiento;
- validación de Jacobianos;
- exportación de trayectorias.

Documentación oficial:

- [Instalación de Ceres](https://ceres-solver.readthedocs.io/latest/installation.html)
- [Tutorial de mínimos cuadrados](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html)
- [Manifolds](https://ceres-solver.readthedocs.io/latest/nnls_modeling.html)
- [Selección de solver](https://ceres-solver.readthedocs.io/latest/solving_faqs.html)

---

#### 7.1.45.5. Preparación de ORB-SLAM3

ORB-SLAM3 requiere, según su documentación oficial:

- compilador C++11;
- Pangolin;
- OpenCV;
- Eigen3;
- Python y NumPy para algunas herramientas;
- dependencias incluidas de DBoW2 y g2o.

Clonado:

```bash
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git
cd ORB_SLAM3

chmod +x build.sh
./build.sh
```

La instalación real depende de que Pangolin, OpenCV y Eigen sean compatibles con el sistema.

El README oficial fue probado originalmente en versiones antiguas de Ubuntu.

Por ello, en una práctica moderna conviene:

```text
usar contenedor

o documentar un sistema concreto

o preparar parches reproducibles

o utilizar una imagen conocida
```

Uso conceptual desde C++:

```cpp
#include "System.h"

int main() {
    const std::string vocabulario = "Vocabulary/ORBvoc.txt";
    const std::string configuracion = "camera.yaml";

    ORB_SLAM3::System slam(
        vocabulario,
        configuracion,
        ORB_SLAM3::System::MONOCULAR,
        true
    );

    while (hay_imagenes()) {
        cv::Mat imagen = siguiente_imagen();
        double timestamp = siguiente_timestamp();

        slam.TrackMonocular(imagen, timestamp);
    }

    slam.Shutdown();
    slam.SaveTrajectoryTUM("trayectoria.txt");
}
```

Para estéreo, RGB-D o modos inerciales cambia el método de tracking y la configuración.

Antes de utilizar una cámara real deben prepararse:

```text
calibración intrínseca

distorsión

transformación cámara-IMU

frecuencia

timestamps

vocabulario

resolución

modelo de cámara
```

Documentación oficial:

- [Repositorio ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)

---

#### 7.1.45.6. Preparación de Cartographer

El core original de Cartographer no recibe desarrollo activo.

La integración ROS2 se mantiene en un repositorio separado.

Antes de instalar debe comprobarse que el paquete existe para:

```bash
echo "$ROS_DISTRO"
```

Instalación binaria cuando esté disponible:

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-cartographer-ros
```

En un workspace desde fuente:

```bash
mkdir -p ~/cartographer_ws/src
cd ~/cartographer_ws/src

git clone -b ros2 \
    https://github.com/ros2/cartographer_ros.git

cd ~/cartographer_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

La rama y las dependencias exactas deben corresponder a la distribución ROS2 utilizada.

Configuración Lua orientativa:

```lua
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "base_link",
  odom_frame = "odom",

  provide_odom_frame = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,

  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
}

MAP_BUILDER.use_trajectory_builder_2d = true

POSE_GRAPH.optimization_problem.huber_scale = 1e1
POSE_GRAPH.optimize_every_n_nodes = 90

return options
```

Este ejemplo muestra:

```text
frames

sensor de rango

odometría

trajectory builder 2D

pose graph

Huber

frecuencia de optimización
```

El lanzamiento exacto depende del paquete, launch file, topics y dataset.

Fuentes oficiales:

- [Repositorio central de Cartographer](https://github.com/cartographer-project/cartographer)
- [Configuración de Cartographer](https://google-cartographer.readthedocs.io/en/latest/configuration.html)
- [Paquete cartographer_ros en ROS Index](https://index.ros.org/p/cartographer_ros/)

---

#### 7.1.45.7. Preparación de RTAB-Map

Instalación de ROS2 cuando exista el binario para la distribución:

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-rtabmap-ros
```

El paquete incluye varios componentes:

```text
rtabmap_slam

rtabmap_odom

rtabmap_sync

rtabmap_viz

rtabmap_launch

rtabmap_msgs

rtabmap_util
```

Compilación del standalone desde fuente:

```bash
git clone https://github.com/introlab/rtabmap.git
cd rtabmap

cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release

cmake --build build -j
sudo cmake --install build
```

La compilación detectará qué backends y sensores están disponibles.

Ejemplo conceptual de lanzamiento ROS2:

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    frame_id:=base_link \
    rgb_topic:=/camera/color/image_raw \
    depth_topic:=/camera/depth/image_raw \
    camera_info_topic:=/camera/color/camera_info \
    approx_sync:=true \
    rtabmap_args:="--delete_db_on_start"
```

Los nombres exactos de topics dependen del driver.

Ejemplo conceptual C++ de detección de loop closure:

```cpp
rtabmap::Rtabmap rtabmap;

rtabmap::ParametersMap parametros;
parametros.insert(
    rtabmap::ParametersPair(
        rtabmap::Parameters::kRtabmapWorkingDirectory(),
        "."
    )
);

rtabmap.init(parametros);

while (hay_datos()) {
    rtabmap::SensorData data = siguiente_dato();
    rtabmap.process(data);

    if (rtabmap.getLoopClosureId() > 0) {
        std::cout
            << "Loop closure con nodo "
            << rtabmap.getLoopClosureId()
            << std::endl;
    }
}

rtabmap.close();
```

Fuentes oficiales:

- [Página oficial de RTAB-Map](https://introlab.github.io/rtabmap/)
- [Repositorio de RTAB-Map](https://github.com/introlab/rtabmap)
- [Instalación](https://github.com/introlab/rtabmap/wiki/installation)
- [Paquete rtabmap_ros en ROS Index](https://index.ros.org/p/rtabmap_ros/)

---

#### 7.1.45.8. Organización futura de los ejemplos

Una estructura recomendable será:

```text
Grafos/
└── 07_herramientas/
    ├── README.md
    ├── requirements.txt
    ├── scipy/
    │   └── 01_pose_graph_scipy.py
    ├── gtsam/
    │   └── 02_pose_graph_gtsam.py
    ├── g2o/
    │   ├── CMakeLists.txt
    │   └── 03_pose_graph_g2o.cpp
    ├── ceres/
    │   ├── CMakeLists.txt
    │   └── 04_pose_graph_ceres.cpp
    ├── orb_slam3/
    │   └── run_demo.sh
    ├── cartographer/
    │   ├── config.lua
    │   └── run_demo.sh
    └── rtabmap/
        └── run_demo.sh
```

Todos los optimizadores de pose graph deberían compartir:

```text
mismas poses reales

mismas mediciones

mismas covarianzas

misma inicialización

mismo loop closure

mismo outlier

mismas métricas
```

Esto permitirá una comparación justa.

---

### 7.1.46. Resultado visual

La primera versión utiliza un pipeline Mermaid y no necesita una GUI ejecutable.

```mermaid
flowchart LR
    A["Sensores"]
    B["Front-end"]
    C["Asociación de datos"]
    D["Grafo"]
    E["Factores"]
    F["Optimizador"]
    G["Trayectoria corregida"]
    H["Mapa"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    F --> H

    S["SciPy"] -. optimización general .-> F
    G2["g2o"] -. vértices y aristas .-> F
    GT["GTSAM"] -. grafos de factores .-> F
    CE["Ceres"] -. residual blocks .-> F

    ORB["ORB-SLAM3"] -. visión completa .-> B
    CAR["Cartographer"] -. LiDAR y submapas .-> B
    RT["RTAB-Map"] -. RGB-D, LiDAR y memoria .-> B
```

El pipeline separa:

```text
entrada sensorial

estimación de mediciones

construcción del grafo

optimización

salida corregida
```

La posición de cada herramienta es importante.

```text
SciPy, g2o, GTSAM y Ceres:
se concentran principalmente en el optimizador

ORB-SLAM3, Cartographer y RTAB-Map:
cubren varias fases del sistema
```

La futura imagen estática podrá utilizar:

```text
<71_pipeline_herramientas.png>:
se hará más adelante si se desea una versión
exportada para presentaciones o documentación externa.
```

La figura debería distinguir mediante bloques:

| Bloque | Ejemplos |
|---|---|
| Sensores | Cámara, LiDAR, IMU, odometría |
| Front-end | OpenCV, ORB, scan matching |
| Asociación | Matching, BoW, RANSAC |
| Representación | Pose graph, factor graph, submapas |
| Optimización | SciPy, g2o, GTSAM, Ceres |
| Sistema completo | ORB-SLAM3, Cartographer, RTAB-Map |
| Middleware | ROS2, TF2 |
| Simulación | Gazebo |
| Visualización | RViz2, Pangolin, GUI de RTAB-Map |

El mensaje visual es:

```text
los sensores no producen
directamente una trayectoria corregida

primero se generan mediciones

las mediciones crean factores

los factores forman un grafo

el optimizador corrige el estado
```

---

### 7.1.47. Vídeo o demostración visual

No es necesario crear un vídeo en la primera versión.

El contenido principal es comparativo y se comprende con:

- tablas;
- ejemplos de API;
- comandos de instalación;
- el pipeline Mermaid;
- futuros scripts reproducibles.

```text
<Vídeo de herramientas de optimización>:
no previsto para la primera versión.
```

Una ampliación futura podría mostrar:

```text
mismo pose graph

→ implementación propia

→ SciPy

→ GTSAM

→ g2o

→ Ceres

→ comparación de trayectorias

→ comparación de tiempos

→ comparación de iteraciones
```

El vídeo solo aportaría valor cuando existan todos los ejemplos ejecutables.

---

### 7.1.48. Resumen rápido

- Una librería de optimización no es un sistema de SLAM completo.
- SciPy es un optimizador general en Python.
- g2o representa vértices y aristas.
- GTSAM representa variables y factores.
- Ceres representa bloques de parámetros y residuos.
- ORB-SLAM3 es un sistema visual completo.
- Cartographer es un sistema de SLAM con sensores de rango y submapas.
- RTAB-Map es un sistema multimodal con loop closure y memoria.
- Todas las herramientas minimizan residuos ponderados.
- Las covarianzas siguen siendo responsabilidad del modelado.
- El gauge debe fijarse.
- Los ángulos deben normalizarse.
- Las transformaciones deben utilizar el sentido correcto.
- Gauss-Newton aparece en optimizadores de grafos.
- Levenberg-Marquardt aparece en g2o, GTSAM y Ceres.
- Dogleg aparece en GTSAM y Ceres.
- SciPy ofrece `trf`, `dogbox` y `lm`.
- Los kernels robustos reducen la influencia de outliers.
- Los kernels no corrigen asociaciones falsas.
- GTSAM añade iSAM2.
- iSAM2 requiere aprender eliminación y Bayes trees.
- Ceres añade autodiferenciación.
- Ceres añade manifolds.
- Ceres explota Schur en bundle adjustment.
- g2o ofrece una API muy natural para pose graph.
- SciPy es la opción más sencilla para empezar.
- GTSAM Python es la siguiente ampliación recomendada.
- g2o y Ceres requieren toolchain C++.
- ORB-SLAM3 incluye g2o modificado.
- ORB-SLAM3 usa DBoW2 para place recognition.
- Cartographer utiliza Ceres.
- Cartographer utiliza submapas y scan matching.
- El core de Cartographer no tiene desarrollo activo.
- La integración ROS2 de Cartographer vive en un fork separado.
- RTAB-Map puede utilizar distintos backends.
- RTAB-Map dispone de integración ROS2 mantenida.
- ROS2 comunica componentes.
- TF2 gestiona marcos.
- OpenCV implementa parte del front-end visual.
- Gazebo permite simulación reproducible.
- Los datasets permiten comparar herramientas.
- Las métricas deben ser comunes.
- La inicialización debe ser la misma.
- Las covarianzas deben ser las mismas.
- Deben fijarse versiones y commits.
- Deben registrarse opciones de compilación.
- Un contenedor puede mejorar la reproducibilidad.
- No conviene instalar todas las herramientas al principio.
- El primer ejemplo obligatorio debería utilizar SciPy.
- La primera ampliación debería utilizar GTSAM.
- Los sistemas completos deben reservarse para demos avanzadas.

---

### 7.1.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Base de vértices, variables, aristas y factores |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos que reciben las librerías |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Objetivo de SciPy, g2o, GTSAM y Ceres |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Modelos de ruido y blanqueado |
| [5.5. Linealización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-linealizaci%C3%B3n) | Convierte factores no lineales en sistemas locales |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Gauss-Newton, LM y regiones de confianza |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Analíticos, numéricos y automáticos |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Ejemplo principal para g2o y GTSAM |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | ORB-SLAM3, Cartographer y RTAB-Map |
| [6.4. Landmarks](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#64-landmarks-en-slam) | GTSAM, g2o, Ceres y bundle adjustment |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#66-asociaci%C3%B3n-de-datos) | Front-end de los sistemas completos |
| [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#67-funciones-robustas) | Robust kernels y loss functions |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#68-slam-multi-robot) | Multi-map, Atlas y fusión de mapas |
| SciPy | Prototipado numérico |
| g2o | Pose graph y bundle adjustment C++ |
| GTSAM | Factor graphs e iSAM2 |
| Ceres | Autodiff, manifolds y Schur |
| ORB-SLAM3 | SLAM visual e inercial |
| Cartographer | SLAM LiDAR y submapas |
| RTAB-Map | RGB-D, LiDAR, loop closure y ROS2 |
| OpenCV | Características y geometría visual |
| ROS2 | Integración de nodos y sensores |
| TF2 | Sistemas de coordenadas |
| Gazebo | Simulación |
| RViz2 | Visualización |
| Pangolin | Visor de ORB-SLAM3 |
| CMake | Construcción C++ |
| Eigen | Álgebra lineal |
| SuiteSparse | Solvers dispersos |
| CHOLMOD | Factorización sparse |
| DBoW2 | Place recognition |
| iSAM2 | Optimización incremental |
| Bayes tree | Estructura incremental de GTSAM |
| Schur complement | Bundle adjustment |
| Manifold | Actualizaciones en espacios geométricos |
| AutoDiff | Jacobianos automáticos |
| Rosbag | Reproducción de sensores |
| Docker | Reproducibilidad |
| TFG | Aplicación y evaluación experimental |

---

### 7.1.50. Siguiente lectura recomendada

Después de este apartado, la ruta recomendada es:

```text
ejemplo propio

→ SciPy

→ GTSAM

→ g2o o Ceres

→ sistema SLAM completo

→ ROS2

→ dataset o Gazebo

→ métricas

→ proyecto final
```

Las siguientes actividades deberían ser:

1. **Ejercicio con SciPy**  
   Reutilizar el pose graph 2D ya implementado y resolverlo con `least_squares`.

2. **Ejercicio con GTSAM**  
   Traducir el mismo grafo a `PriorFactorPose2` y `BetweenFactorPose2`.

3. **Comparación de optimizadores**  
   Mantener mediciones, covarianzas e inicialización idénticas.

4. **Robustez**  
   Introducir una arista falsa y comparar pérdidas.

5. **Dataset `.g2o`**  
   Leer un problema real y exportar la trayectoria optimizada.

6. **Ceres o g2o**  
   Crear una primera práctica C++ reproducible.

7. **Sistema completo**  
   Ejecutar ORB-SLAM3, Cartographer o RTAB-Map sobre un dataset.

8. **ROS2 y Gazebo**  
   Generar una rosbag y repetir exactamente el experimento.

9. **Proyecto final**  
   Formular una hipótesis, medirla y documentarla.

> **Idea de continuidad:**  
> Las librerías reales automatizan una parte importante de la optimización, pero todas necesitan un modelo correcto. Las variables deben pertenecer al espacio adecuado, las mediciones deben usar marcos coherentes, las covarianzas deben representar la incertidumbre, las asociaciones deben verificarse y el gauge debe fijarse. El aprendizaje más sólido consiste en resolver primero un problema pequeño desde cero, repetirlo con SciPy, traducirlo después a GTSAM o g2o y, finalmente, observar cómo esos mismos conceptos aparecen dentro de un sistema completo como ORB-SLAM3, Cartographer o RTAB-Map.

---

## Fuentes oficiales de herramientas

- [Repositorio de g2o](https://github.com/RainerKuemmerle/g2o)
- [GTSAM: Get Started](https://gtsam.org/get_started/)
- [GTSAM: tutorial de grafos de factores](https://gtsam.org/tutorials/intro.html)
- [GTSAM: documentación de iSAM2](https://gtsam.org/doxygen/a04947.html)
- [Ceres Solver: instalación](https://ceres-solver.readthedocs.io/latest/installation.html)
- [Ceres Solver: tutorial](https://ceres-solver.readthedocs.io/latest/tutorial.html)
- [Ceres Solver: manifolds](https://ceres-solver.readthedocs.io/latest/nnls_modeling.html)
- [SciPy optimize](https://docs.scipy.org/doc/scipy/reference/optimize.html)
- [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)
- [Cartographer](https://github.com/cartographer-project/cartographer)
- [Configuración de Cartographer](https://google-cartographer.readthedocs.io/en/latest/configuration.html)
- [Cartographer ROS2](https://index.ros.org/p/cartographer_ros/)
- [RTAB-Map](https://introlab.github.io/rtabmap/)
- [Repositorio de RTAB-Map](https://github.com/introlab/rtabmap)
- [RTAB-Map ROS2](https://index.ros.org/p/rtabmap_ros/)

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

> **Estado:** apartado preparado para su desarrollo.

Incluirá ejercicios progresivos, figuras, animaciones y comprobaciones de resultados.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (6)](#indice-grafos-6)

---

---

---

---

## ⬅️ Volver a las páginas anteriores

[Volver a la página 5 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

[Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

También puedes regresar directamente a:

- [Índice de Grafos (6)](#indice-grafos-6)
- [Índice de Grafos (5)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#indice-grafos-5)
- [Índice de Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#indice-grafos-4)
- [Índice de Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#indice-grafos-3)
- [Índice de Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#indice-grafos-2)
- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)
