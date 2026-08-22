<a id="grafos-7"></a>

# Grafos (7)

> **Continuación:** esta página desarrolla **6.8–8.10 · Multi-robot, herramientas, ejercicios y Proyecto Final**. El índice maestro está en [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos).

## ⬅️ Páginas anteriores

- [Grafos — 1–3.4 · Fundamentos, representación y primeros algoritmos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(2) — 3.5–3.10 · Algoritmos avanzados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(3) — 4–5.2 · Robótica e inicio de optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(4) — 5.3–5.7 · Coste, incertidumbre y optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(5) — 6–6.3 · Introducción a Graph SLAM, pose graph y loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(6) — 6.4–6.7 · Landmarks, asociación de datos y robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

<a id="indice-grafos-7"></a>

## 📑 Índice de esta página

  - [6.8. SLAM multi-robot](#6-8-slam-multi-robot)
- [7. Herramientas y ejercicios](#7-herramientas-y-ejercicios)
  - [7.1. Librerías y herramientas de optimización de grafos](#7-1-librerias-y-herramientas-de-optimizacion-de-grafos)
  - [7.2. Ejemplos visuales y ejercicios básicos](#7-2-ejemplos-visuales-y-ejercicios-basicos)
- [8. Proyecto Final — Graph SLAM 2D robusto](#8-proyecto-final-graph-slam-2d-robusto)
  - [8.1. Problema, objetivos y criterios de éxito](#8-1-problema-objetivos-y-criterios-de-exito)
  - [8.2. Conceptos integrados y arquitectura](#8-2-conceptos-integrados-y-arquitectura)
  - [8.3. Generación de datos y *ground truth*](#8-3-generacion-de-datos-y-star-ground-truth-star)
  - [8.4. Construcción del pose graph](#8-4-construccion-del-pose-graph)
  - [8.5. Residuos, incertidumbre y optimización](#8-5-residuos-incertidumbre-y-optimizacion)
  - [8.6. Loop closure, outliers y robustez](#8-6-loop-closure-outliers-y-robustez)
  - [8.7. Tests, métricas y validación](#8-7-tests-metricas-y-validacion)
  - [8.8. Visualización y resultados](#8-8-visualizacion-y-resultados)
  - [8.9. Extensiones con landmarks, ROS2 y Gazebo](#8-9-extensiones-con-landmarks-ros2-y-gazebo)
  - [8.10. Entregables y criterio de finalización](#8-10-entregables-y-criterio-de-finalizacion)

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

El SLAM multi-robot estudia cómo varios robots pueden construir mapas de forma cooperativa.

Cada robot puede comenzar en un sistema de coordenadas diferente.

Por ejemplo:

```text
robot A:
construye un mapa en el marco WA

robot B:
construye un mapa en el marco WB
```

Mientras no exista una relación entre ambos marcos, los dos mapas permanecen separados.

Cada robot puede optimizar correctamente su propio grafo, pero todavía no se conoce cómo colocar un mapa respecto al otro.

La fusión comienza cuando los robots detectan:

- un lugar común;
- un landmark compartido;
- una observación relativa entre robots;
- una pose reconocida por ambos;
- una transformación estimada mediante matching;
- una comunicación directa con medición relativa.

La restricción inter-robot permite estimar:

```math
T_{W_AW_B}
```

o, equivalentemente:

```math
T_{W_BW_A}
```

Esta transformación conecta los dos sistemas de coordenadas.

Una vez añadida al grafo, la optimización puede alinear ambas trayectorias y construir un mapa común.

```mermaid
flowchart LR
    A["Robot A<br/>grafo GA"]
    B["Robot B<br/>grafo GB"]
    CA["Candidatos de lugares A"]
    CB["Candidatos de lugares B"]
    M["Matching inter-robot"]
    V["Verificación geométrica"]
    E["Restricción inter-robot"]
    G["Grafo global"]
    O["Optimización conjunta"]
    F["Mapa fusionado"]

    A --> CA
    B --> CB
    CA --> M
    CB --> M
    M --> V
    V --> E
    E --> G
    A --> G
    B --> G
    G --> O
    O --> F
```

La idea central es:

```text
cada robot construye un grafo local

los grafos viven en marcos distintos

una observación compartida
estima la transformación entre marcos

la restricción inter-robot
conecta ambos grafos

la optimización conjunta
produce un mapa común
```

---

### 6.8.1. Idea general

En SLAM de un único robot, todas las poses pertenecen normalmente al mismo sistema global.

En SLAM multi-robot pueden existir varios sistemas locales:

```math
W_0,
W_1,
\ldots,
W_R
```

Cada robot:

```math
r
```

mantiene una trayectoria:

```math
X^{(r)}
=
\left\{
x_0^{(r)},
x_1^{(r)},
\ldots,
x_{N_r}^{(r)}
\right\}
```

y un conjunto de factores locales:

```math
\mathcal{F}^{(r)}
```

La fusión requiere factores que conecten variables de robots diferentes.

---

### 6.8.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir SLAM multi-robot;
2. distinguir mapa local y mapa global;
3. distinguir marco de robot y marco compartido;
4. representar dos grafos separados;
5. identificar variables pertenecientes a robots distintos;
6. definir una restricción inter-robot;
7. estimar una transformación entre mapas;
8. invertir una transformación entre marcos;
9. componer transformaciones;
10. interpretar una observación pose-pose inter-robot;
11. interpretar un landmark compartido;
12. comprender el problema de gauge;
13. decidir qué marco se fija;
14. entender la alineación rígida 2D;
15. entender la alineación rígida 3D;
16. distinguir alineación y optimización conjunta;
17. comprender el efecto de una única restricción inter-robot;
18. comprender el efecto de varias restricciones;
19. reconocer configuraciones degeneradas;
20. detectar restricciones inter-robot falsas;
21. aplicar funciones robustas;
22. relacionar asociación de datos y fusión;
23. relacionar loop closure y encuentro de robots;
24. interpretar la covarianza de una transformación;
25. propagar incertidumbre entre mapas;
26. construir un grafo global;
27. distinguir arquitectura centralizada;
28. distinguir arquitectura descentralizada;
29. distinguir arquitectura distribuida;
30. comprender el papel de la comunicación;
31. reconocer problemas de latencia;
32. reconocer problemas de ancho de banda;
33. entender la consistencia de identificadores;
34. entender la sincronización temporal;
35. interpretar submapas;
36. comprender el intercambio de keyframes;
37. comprender el intercambio de descriptores;
38. comprender la privacidad de mapas;
39. relacionar el tema con ROS2;
40. reconocer errores comunes;
41. comparar fusión temprana y tardía;
42. interpretar métricas de alineación;
43. interpretar métricas de trayectoria;
44. interpretar conectividad del grafo;
45. preparar el código del apartado;
46. interpretar la figura antes/después;
47. planificar la animación;
48. resumir la fusión paso a paso;
49. conectar con otras páginas;
50. preparar la siguiente lectura.

---

### 6.8.3. Dos robots, dos grafos

Supongamos dos robots:

```text
robot A

robot B
```

El robot A construye:

```math
G_A
=
\left(
V_A,
E_A
\right)
```

El robot B construye:

```math
G_B
=
\left(
V_B,
E_B
\right)
```

Inicialmente:

```math
V_A\cap V_B
=
\varnothing
```

y no existe ninguna arista entre ambos conjuntos.

El grafo global es simplemente una unión desconectada:

```math
G
=
G_A
\cup
G_B
```

---

### 6.8.4. Grafo desconectado

Antes de detectar una relación común:

```text
x0A ─ x1A ─ x2A ─ x3A

x0B ─ x1B ─ x2B ─ x3B
```

Los dos componentes son independientes.

Cada uno puede tener su propio prior.

Sin una restricción inter-robot, no existe información para determinar la posición relativa de un mapa respecto al otro.

---

### 6.8.5. Sistemas de referencia locales

El robot A puede utilizar:

```math
W_A
```

El robot B puede utilizar:

```math
W_B
```

Una pose de A se representa como:

```math
T_{W_AA_i}
```

Una pose de B se representa como:

```math
T_{W_BB_j}
```

Las dos matrices no pueden compararse directamente porque están expresadas en marcos diferentes.

---

### 6.8.6. Transformación entre mapas

Para expresar el mapa B en el marco de A se necesita:

```math
T_{W_AW_B}
```

Entonces:

```math
T_{W_AB_j}
=
T_{W_AW_B}
T_{W_BB_j}
```

Esta ecuación transforma cada pose del robot B al sistema del robot A.

---

### 6.8.7. Transformación inversa

La transformación contraria es:

```math
T_{W_BW_A}
=
T_{W_AW_B}^{-1}
```

Por tanto:

```math
T_{W_BA_i}
=
T_{W_BW_A}
T_{W_AA_i}
```

La dirección elegida debe mantenerse coherente.

---

### 6.8.8. Restricción inter-robot

Una restricción inter-robot conecta una pose de A con una pose de B.

```math
z_{ij}^{AB}
```

puede representar:

```math
T_{A_iB_j}
```

El factor conecta:

```math
x_i^{(A)}
\longleftrightarrow
x_j^{(B)}
```

y su residuo compara la medición con la predicción del estado actual.

---

### 6.8.9. Predicción inter-robot

Si todas las poses se expresan en un marco global común:

```math
T_{WA_i}
```

y:

```math
T_{WB_j}
```

la predicción relativa es:

```math
\hat T_{A_iB_j}
=
T_{WA_i}^{-1}
T_{WB_j}
```

El residuo puede definirse mediante:

```math
E_{ij}
=
\left(
Z_{ij}^{AB}
\right)^{-1}
\hat T_{A_iB_j}
```

En 2D se transforma posteriormente en un vector de error:

```math
e_{ij}
=
\operatorname{Log}
\left(
E_{ij}
\right)
```

---

### 6.8.10. Restricción mediante lugar común

Los robots no necesitan verse físicamente.

Pueden reconocer el mismo lugar en momentos diferentes.

```text
robot A:
observa una plaza

robot B:
observa la misma plaza más tarde
```

El reconocimiento produce un candidato.

La verificación geométrica estima una transformación relativa.

Esa transformación se convierte en una arista inter-robot.

---

### 6.8.11. Encuentro directo entre robots

Otra posibilidad es un encuentro directo.

Los robots pueden estimar su pose relativa mediante:

- visión;
- LiDAR;
- UWB;
- marcadores;
- AprilTags;
- odometría visual compartida;
- sensores de rango;
- detección mutua.

La medición puede ser:

```math
z_{ij}^{AB}
=
\begin{bmatrix}
\Delta x\\
\Delta y\\
\Delta\theta
\end{bmatrix}
```

---

### 6.8.12. Landmark compartido

Los robots también pueden observar un mismo landmark.

```text
robot A:
x_i^A ─ l_k

robot B:
x_j^B ─ l_k
```

El landmark compartido conecta indirectamente los dos subgrafos.

En un grafo conjunto:

```math
x_i^A
\longleftrightarrow
l_k
\longleftrightarrow
x_j^B
```

---

### 6.8.13. Identificadores de landmarks

El problema principal es saber si dos observaciones corresponden al mismo landmark físico.

Los robots pueden utilizar:

- identificadores explícitos;
- descriptores visuales;
- geometría;
- semántica;
- posición aproximada;
- historial compartido.

Una identidad incorrecta produce una restricción falsa entre mapas.

---

### 6.8.14. Asociación de datos inter-robot

La asociación inter-robot compara elementos generados por sistemas diferentes.

Puede operar sobre:

```text
keypoints

keyframes

submapas

landmarks

nubes de puntos

lugares completos

objetos semánticos
```

La asociación debe considerar que los marcos iniciales no están alineados.

---

### 6.8.15. Descriptores invariantes

Antes de conocer la transformación entre mapas conviene utilizar descriptores que no dependan fuertemente del marco global.

Ejemplos conceptuales:

- descriptores visuales locales;
- bag of words;
- descriptores globales de imagen;
- histogramas de scan;
- descriptores de submapa;
- relaciones internas entre landmarks.

Después se realiza la verificación geométrica.

---

### 6.8.16. Alineación rígida 2D

En un entorno plano, la transformación entre mapas puede representarse mediante:

```math
T_{W_AW_B}
=
\begin{bmatrix}
R(\phi)&t\\
0&1
\end{bmatrix}
```

donde:

```math
R(\phi)
=
\begin{bmatrix}
\cos\phi&-\sin\phi\\
\sin\phi&\cos\phi
\end{bmatrix}
```

y:

```math
t
=
\begin{bmatrix}
t_x\\
t_y
\end{bmatrix}
```

---

### 6.8.17. Correspondencias de puntos

Supongamos correspondencias:

```math
p_k^{A}
\longleftrightarrow
p_k^{B}
```

Se busca:

```math
R,
t
```

que minimicen:

```math
F(R,t)
=
\sum_k
\left\|
p_k^A
-
\left(
Rp_k^B+t
\right)
\right\|_2^2
```

Con suficientes puntos no degenerados, la transformación puede estimarse mediante SVD.

---

### 6.8.18. Centroides

Los centroides son:

```math
\bar p^A
=
\frac{1}{N}
\sum_k p_k^A
```

```math
\bar p^B
=
\frac{1}{N}
\sum_k p_k^B
```

Los puntos centrados son:

```math
q_k^A
=
p_k^A-\bar p^A
```

```math
q_k^B
=
p_k^B-\bar p^B
```

---

### 6.8.19. Matriz de correlación

La matriz de correlación puede construirse como:

```math
H
=
\sum_k
q_k^B
\left(
q_k^A
\right)^T
```

Su descomposición es:

```math
H
=
U\Sigma V^T
```

La rotación estimada es:

```math
R
=
VU^T
```

con corrección de reflexión cuando sea necesario.

---

### 6.8.20. Traslación estimada

Una vez obtenida la rotación:

```math
t
=
\bar p^A
-
R\bar p^B
```

La transformación inicial queda determinada.

Esta alineación puede utilizarse para inicializar la optimización conjunta.

---

### 6.8.21. Alineación a partir de poses

Si se conocen poses correspondientes:

```math
x_i^A
\longleftrightarrow
x_j^B
```

cada par proporciona una estimación de la transformación entre mapas.

En matrices:

```math
T_{W_AW_B}^{(ij)}
=
T_{W_AA_i}
T_{A_iB_j}
T_{W_BB_j}^{-1}
```

Varias estimaciones pueden combinarse de forma robusta.

---

### 6.8.22. Una sola restricción

En 2D, una medición pose-pose completa puede determinar una transformación rígida entre dos mapas.

Sin embargo, una única restricción es frágil.

Puede contener:

- ruido;
- ambigüedad;
- error de calibración;
- asociación falsa;
- geometría degenerada.

Por ello se prefieren varias restricciones consistentes.

---

### 6.8.23. Varias restricciones inter-robot

Con varias aristas:

```math
\mathcal{E}_{AB}
=
\left\{
e_0^{AB},
e_1^{AB},
\ldots,
e_K^{AB}
\right\}
```

la transformación se estima de forma redundante.

La optimización distribuye el error entre:

- poses de A;
- poses de B;
- transformación entre mapas;
- posibles landmarks compartidos.

---

### 6.8.24. Consistencia conjunta

Dos restricciones inter-robot pueden ser individualmente plausibles pero mutuamente incompatibles.

La composición alrededor de un ciclo debe aproximarse a la identidad.

Por ejemplo:

```math
T_{A_iB_j}
T_{B_jB_m}
T_{B_mA_n}
T_{A_nA_i}
\approx
I
```

Una discrepancia elevada indica inconsistencia.

---

### 6.8.25. Gauge freedom

Si no se fija ningún marco global, el grafo completo puede trasladarse y rotarse sin cambiar los residuos relativos.

En 2D existen tres grados de libertad globales:

```math
x
```

```math
y
```

```math
\theta
```

Debe fijarse un marco de referencia.

---

### 6.8.26. Elección del marco global

Una opción habitual es adoptar el marco del robot A:

```math
W=W_A
```

Entonces:

```math
T_{WW_A}
=
I
```

El mapa B se transforma hacia A.

Otra opción es utilizar un marco externo compartido.

---

### 6.8.27. Prior global

Puede fijarse la primera pose del robot A:

```math
x_0^A
```

mediante un prior fuerte.

Esto elimina la libertad de gauge global.

El robot B no necesita un prior absoluto independiente una vez conectado con A.

---

### 6.8.28. Dos priors incompatibles

Si ambos robots tienen priors absolutos incompatibles, la fusión puede quedar sobre-restringida.

Ejemplo:

```text
robot A:
cree comenzar en el origen

robot B:
también cree comenzar en el mismo origen

realidad:
sus orígenes físicos son distintos
```

Los priors deben interpretarse en sus marcos correctos.

---

### 6.8.29. Fusión de grafos

El grafo global puede escribirse como:

```math
G
=
\left(
V_A\cup V_B,
E_A\cup E_B\cup E_{AB}
\right)
```

donde:

```math
E_{AB}
```

contiene las restricciones inter-robot.

Antes de añadir:

```math
E_{AB}
```

el grafo tiene dos componentes conexas.

Después puede convertirse en un único componente.

---

### 6.8.30. Optimización conjunta

La solución global es:

```math
Y^*
=
\arg\min_Y
\left[
\sum_{i\in E_A}
F_i
+
\sum_{j\in E_B}
F_j
+
\sum_{k\in E_{AB}}
F_k
\right]
```

El estado incluye poses de ambos robots.

Opcionalmente incluye:

- landmarks;
- transformaciones de submapas;
- extrínsecas;
- escalas;
- relojes;
- variables de activación.

---

### 6.8.31. Alineación inicial y refinamiento

La fusión suele realizarse en dos fases.

#### Inicialización

Se estima una transformación aproximada:

```math
\hat T_{W_AW_B}
```

#### Refinamiento

Se añade la restricción al grafo y se optimizan las poses.

```text
alineación:
coloca aproximadamente los mapas

optimización:
reparte los errores y mejora la consistencia
```

---

### 6.8.32. Fusión de submapas

En lugar de intercambiar todas las poses, cada robot puede construir submapas.

Cada submapa tiene una pose:

```math
S_k^{(r)}
```

Las restricciones pueden conectar submapas completos.

Ventajas:

- menos variables;
- menor ancho de banda;
- optimización más compacta;
- intercambio incremental.

---

### 6.8.33. Fusión temprana

En una fusión temprana, los robots comparten información durante la exploración.

Ventajas:

- correcciones rápidas;
- coordinación;
- reducción temprana de deriva;
- planificación cooperativa.

Inconvenientes:

- dependencia de comunicación;
- mayor tráfico;
- sincronización más compleja.

---

### 6.8.34. Fusión tardía

En una fusión tardía, cada robot construye su mapa local y la unión se realiza después.

Ventajas:

- autonomía local;
- tolerancia a pérdida de comunicación;
- menor dependencia temporal.

Inconvenientes:

- mayor deriva acumulada;
- búsqueda global más difícil;
- posible inconsistencia entre mapas.

---

### 6.8.35. Arquitectura centralizada

Todos los robots envían información a un servidor.

El servidor:

- recibe keyframes;
- recibe restricciones;
- mantiene el grafo global;
- optimiza;
- devuelve correcciones.

Ventajas:

- visión completa;
- implementación clara;
- optimización global directa.

Inconvenientes:

- punto único de fallo;
- cuello de botella;
- consumo de ancho de banda.

---

### 6.8.36. Arquitectura descentralizada

Cada robot conserva su propio estado.

Los robots intercambian información con sus vecinos.

No existe un servidor central obligatorio.

El consenso puede requerir múltiples rondas de comunicación.

---

### 6.8.37. Arquitectura distribuida

En una arquitectura distribuida, la optimización se divide entre robots.

Cada robot actualiza variables locales y comparte información de frontera.

Pueden intercambiarse:

- estimaciones;
- gradientes;
- bloques de Hessiana;
- variables separadoras;
- transformaciones de submapa.

La implementación es más compleja.

---

### 6.8.38. Comunicación

La cooperación depende de qué se transmite.

Puede compartirse:

```text
trayectorias completas

keyframes

descriptores

landmarks

nubes de puntos

submapas

factores

matrices de información

solo candidatos de loop closure
```

El diseño debe equilibrar precisión y ancho de banda.

---

### 6.8.39. Latencia y mensajes fuera de orden

Una restricción inter-robot puede llegar tarde.

En ese momento:

- las poses ya han cambiado;
- el submapa puede haber sido marginalizado;
- los identificadores pueden haber sido renumerados;
- la covarianza puede haberse actualizado.

El sistema debe conservar referencias estables.

---

### 6.8.40. Sincronización temporal

Los robots pueden tener relojes diferentes.

Una medición directa entre robots requiere conocer:

```math
t_A
```

y:

```math
t_B
```

Si existe un desfase:

```math
\Delta t
```

la pose relativa puede asociarse a estados incorrectos.

La sincronización es especialmente importante cuando los robots se mueven rápidamente.

---

### 6.8.41. Incertidumbre de la transformación

La estimación:

```math
\hat T_{W_AW_B}
```

tiene covarianza.

Una restricción precisa debe tener mayor información.

Una coincidencia débil debe introducir una matriz de información menor.

No conviene tratar todas las fusiones como igualmente fiables.

---

### 6.8.42. Restricciones inter-robot falsas

Un falso lugar común puede conectar mapas incorrectamente.

Consecuencias:

- alineación errónea;
- rotación global incorrecta;
- deformación de ambos mapas;
- colapso de trayectorias;
- falsa proximidad entre regiones.

Se requieren:

- asociación de datos;
- verificación geométrica;
- RANSAC;
- consistencia de ciclos;
- kernels robustos.

---

### 6.8.43. Métricas de evaluación

La fusión puede evaluarse mediante:

- error de transformación entre mapas;
- RMSE de posición;
- RMSE angular;
- error de trayectoria absoluta;
- error relativo;
- error de landmarks;
- número de restricciones inter-robot;
- precision de asociaciones;
- recall de encuentros;
- tiempo hasta la fusión;
- ancho de banda;
- tamaño del grafo;
- tiempo de optimización.

---

### 6.8.44. Errores comunes

#### Comparar coordenadas de mapas distintos directamente

Las poses no pertenecen al mismo marco.

#### Sumar traslaciones sin rotarlas

La composición de transformaciones no es una suma vectorial simple.

#### Utilizar la transformación en sentido inverso

Se aplica:

```math
T_{W_BW_A}
```

cuando se necesitaba:

```math
T_{W_AW_B}
```

#### No fijar el gauge global

La Hessiana conserva direcciones nulas.

#### Mantener dos priors absolutos incompatibles

Los mapas quedan artificialmente forzados.

#### Confundir pose del robot y transformación entre mapas

Son variables con significados diferentes.

#### Alinear solo los puntos y olvidar las orientaciones

Las poses requieren consistencia angular.

#### No normalizar ángulos

Los residuos cercanos a $\pm\pi$ se calculan mal.

#### Utilizar una única correspondencia débil

La fusión queda expuesta a un falso positivo.

#### No verificar la transformación

El descriptor solo genera una hipótesis.

#### No utilizar RANSAC

Los outliers dominan la estimación inicial.

#### No comprobar consistencia de ciclos

Varias restricciones incompatibles pasan al grafo.

#### Aceptar todas las restricciones inter-robot con la misma información

Se ignora su calidad.

#### No aplicar robustez

Una arista falsa puede deformar ambos mapas.

#### Confiar solo en robustez

Un kernel no corrige la identidad falsa.

#### No distinguir marcos en los nombres

Variables de robots distintos se confunden.

#### Reutilizar identificadores de pose

`x3` puede referirse a dos robots diferentes.

#### No incluir el identificador del robot

Conviene utilizar nombres como:

```text
A_x3

B_x3
```

#### Fusionar mapas antes de tener una inicialización razonable

La optimización puede converger a un mínimo incorrecto.

#### No transformar covarianzas

La incertidumbre debe expresarse en el marco correspondiente.

#### Ignorar la correlación

Las estimaciones compartidas pueden no ser independientes.

#### Contar información dos veces

Compartir un submapa y además todos sus factores puede duplicar evidencia.

#### No controlar versiones

Un robot puede optimizar usando una copia antigua del mapa remoto.

#### No registrar la procedencia de cada factor

La depuración distribuida se vuelve difícil.

#### No conservar marcas temporales

Las mediciones directas se asocian a poses incorrectas.

#### No manejar mensajes duplicados

La misma arista se añade varias veces.

#### No detectar desconexiones de red

La arquitectura supone comunicación continua.

#### No permitir funcionamiento autónomo

Un robot queda bloqueado cuando pierde conexión.

#### No limitar el ancho de banda

Las nubes de puntos saturan la red.

#### Compartir datos densos innecesarios

Puede ser suficiente transmitir descriptores o submapas.

#### No proteger identificadores globales

Se crean colisiones entre robots.

#### No revisar calibraciones entre sensores

La restricción inter-robot incluye sesgos sistemáticos.

#### No revisar escalas en SLAM monocular

Dos mapas pueden tener escalas diferentes.

#### Aplicar solo una transformación rígida cuando existe escala desconocida

Puede ser necesaria una similitud:

```math
Sim(3)
```

#### No detectar degeneración geométrica

Puntos colineales pueden no determinar bien la rotación.

#### No medir el solapamiento

Una alineación con poca región común es inestable.

#### No comparar antes y después

La calidad de la fusión no queda cuantificada.

#### Evaluar solo el coste final

Un coste bajo puede corresponder a una fusión global incorrecta.

#### No mostrar el marco seleccionado

La interpretación visual queda ambigua.

#### No separar detección y optimización

La propuesta de encuentro se confunde con la fusión aceptada.

#### No marcar restricciones inter-robot

Deben distinguirse de la odometría local.

#### No comprobar conectividad

Puede seguir existiendo más de un componente.

#### No verificar que todos los robots quedan anclados

Un subgrafo puede permanecer libre.

#### No comprobar reproducibilidad

El ejemplo didáctico debe producir siempre la misma fusión.

---

### 6.8.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `08_multi_robot_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/08_multi_robot_slam.py)

El script construye un ejemplo determinista con dos robots.

Cada robot genera primero un pose graph local en su propio sistema de coordenadas:

```text
robot A:
A_x0 ─ A_x1 ─ ... ─ A_x9

robot B:
B_x0 ─ B_x1 ─ ... ─ B_x9
```

Antes de encontrar lugares comunes, los dos grafos forman dos componentes conexas independientes.

Después se crean cuatro candidatos inter-robot:

```text
c0:
A_x2 ↔ B_x2
correcto

c1:
A_x5 ↔ B_x5
correcto

c2:
A_x8 ↔ B_x8
correcto

c3:
A_x1 ↔ B_x7
alias perceptual falso
```

RANSAC utiliza los lugares compartidos para estimar la transformación:

```math
T_{W_AW_B}
```

La transformación inicial alinea el mapa del robot B con el marco del robot A.

Después se crean tres factores inter-robot y se optimiza el grafo conjunto mediante Levenberg-Marquardt.

El experimento contiene:

```text
2 robots

10 poses por robot

18 restricciones de odometría

1 prior global sobre A_x0

4 candidatos de lugares comunes

3 restricciones inter-robot aceptadas

1 candidato falso rechazado

20 poses

60 variables escalares

22 factores totales
```

Los parámetros deterministas son:

```python
SIGMAS_PRIOR = np.array([0.025, 0.025, np.deg2rad(0.8)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.065, 0.065, np.deg2rad(1.6)], dtype=float)
SIGMAS_INTER_ROBOT = np.array([0.11, 0.11, np.deg2rad(2.5)], dtype=float)
SIGMAS_INTER_ROBOT_FALSA = np.array([0.10, 0.10, np.deg2rad(2.0)], dtype=float)
DELTA_HUBER = 2.5
UMBRAL_RANSAC = 0.55
MIN_INLIERS_RANSAC = 3
MAX_ITERACIONES_LM = 18
DAMPING_INICIAL = 1e-3
EPSILON_JACOBIANO = 1e-6
TOLERANCIA_PASO = 1e-8


```

No se utilizan números aleatorios.

---

#### Transformación entre mapas

El mapa B se expresa inicialmente en su marco local:

```math
W_B
```

El mapa común utiliza el marco del robot A:

```math
W=W_A
```

Una pose de B se transforma mediante:

```math
T_{W_AB_j}
=
T_{W_AW_B}
T_{W_BB_j}
```

La predicción de una medición inter-robot es:

```math
\hat T_{A_iB_j}
=
T_{W_AA_i}^{-1}
T_{W_AB_j}
```

El residuo compara la predicción con la medición:

```math
E_{ij}
=
\left(
Z_{ij}^{AB}
\right)^{-1}
\hat T_{A_iB_j}
```

La discrepancia normalizada es:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

Los factores inter-robot utilizan Huber:

```math
w_i
=
\begin{cases}
1,
&
r_i\le\delta
\\
\frac{\delta}{r_i},
&
r_i>\delta
\end{cases}
```

con:

```math
\delta=2.5
```

---

### Funciones utilizadas

Las siguientes funciones pertenecen al script principal y realizan la creación de los grafos, la estimación geométrica, el cálculo de residuos, la optimización y las validaciones.

No se incluyen las funciones destinadas exclusivamente a preparar los fotogramas de la demostración ni el punto de entrada que abre la representación.


### 6.8.45.1. Geometría y transformaciones en $SE(2)$


Este bloque define las operaciones necesarias para componer, invertir y transformar poses entre los marcos de ambos robots.

#### Normalización angular

Normaliza un ángulo o array de ángulos al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo o array de ángulos al intervalo [-pi, pi)."""

    return (np.asarray(angulo) + pi) % (2.0 * pi) - pi
```

#### Validar pose

Valida una pose SE(2) almacenada como [x, y, theta].

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose SE(2) almacenada como [x, y, theta]."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe tener forma (3,), no {pose.shape}.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} contiene valores no finitos.")
    pose = pose.copy()
    pose[2] = float(normalizar_angulo(pose[2]))
    return pose
```

#### Validar trayectoria

Valida una trayectoria de poses SE(2).

```python
def validar_trayectoria(trayectoria, numero_poses=None, nombre="trayectoria"):
    """Valida una trayectoria de poses SE(2)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if numero_poses is not None and len(trayectoria) != numero_poses:
        raise ValueError(
            f"{nombre} debe tener {numero_poses} poses, no {len(trayectoria)}."
        )
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} contiene valores no finitos.")
    trayectoria = trayectoria.copy()
    trayectoria[:, 2] = normalizar_angulo(trayectoria[:, 2])
    return trayectoria
```

#### Matriz de rotación 2D

Devuelve la matriz de rotación plana asociada a un ángulo.

```python
def rotacion_2d(angulo):
    """Devuelve la matriz de rotación plana asociada a un ángulo."""

    return np.array(
        [[cos(float(angulo)), -sin(float(angulo))],
         [sin(float(angulo)), cos(float(angulo))]],
        dtype=float,
    )
```

#### Conversión de pose a matriz de $SE(2)$

Convierte [x, y, theta] en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte [x, y, theta] en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    matriz = np.eye(3, dtype=float)
    matriz[:2, :2] = rotacion_2d(theta)
    matriz[:2, 2] = [x, y]
    return matriz
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en [x, y, theta].

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en [x, y, theta]."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz SE(2) debe tener forma (3, 3).")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz SE(2) contiene valores no finitos.")
    theta = atan2(matriz[1, 0], matriz[0, 0])
    return validar_pose([matriz[0, 2], matriz[1, 2], theta])
```

#### Composición de poses

Compone dos poses SE(2): T_ac = T_ab T_bc.

```python
def componer_poses_se2(pose_a, pose_b):
    """Compone dos poses SE(2): T_ac = T_ab T_bc."""

    return matriz_a_pose_se2(pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b))
```

#### Inversión de una pose

Calcula la pose inversa en SE(2).

```python
def invertir_pose_se2(pose):
    """Calcula la pose inversa en SE(2)."""

    return matriz_a_pose_se2(np.linalg.inv(pose_a_matriz_se2(pose)))
```

#### Movimiento relativo entre dos poses

Calcula la transformación relativa desde origen hasta destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula la transformación relativa desde origen hasta destino."""

    return componer_poses_se2(invertir_pose_se2(pose_origen), pose_destino)
```

#### Aplicación de un incremento local

Aplica un incremento local a una pose SE(2).

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica un incremento local a una pose SE(2)."""

    return componer_poses_se2(pose, validar_pose(incremento, "incremento"))
```

#### Transformación de una trayectoria completa

Expresa todas las poses de una trayectoria en otro marco.

```python
def transformar_trayectoria(trayectoria, transformacion):
    """Expresa todas las poses de una trayectoria en otro marco."""

    trayectoria = validar_trayectoria(trayectoria)
    transformacion = validar_pose(transformacion, "transformacion")
    return np.vstack(
        [componer_poses_se2(transformacion, pose) for pose in trayectoria]
    )
```

### 6.8.45.2. Incertidumbre y construcción de trayectorias locales


Estas funciones crean las trayectorias reales, las expresan en marcos locales diferentes y generan odometrías con deriva determinista.

#### Creación de una covarianza diagonal

Crea una matriz de covarianza diagonal a partir de desviaciones típicas.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una matriz de covarianza diagonal a partir de desviaciones típicas."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (3,) or np.any(sigmas <= 0.0):
        raise ValueError("Las sigmas deben ser tres valores positivos.")
    return np.diag(sigmas**2)
```

#### Cálculo de la matriz de información

Calcula la matriz de información como inversa de la covarianza.

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la matriz de información como inversa de la covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma (3, 3).")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Trayectorias globales reales

Crea dos trayectorias globales con tres lugares visitados por ambos robots.

```python
def crear_trayectorias_globales_reales():
    """Crea dos trayectorias globales con tres lugares visitados por ambos robots."""

    trayectoria_a = np.array(
        [
            [0.0, 0.0, np.deg2rad(0.0)],
            [1.45, 0.18, np.deg2rad(8.0)],
            [3.00, 0.80, np.deg2rad(22.0)],
            [4.25, 1.85, np.deg2rad(42.0)],
            [4.82, 3.18, np.deg2rad(72.0)],
            [4.40, 4.60, np.deg2rad(108.0)],
            [3.18, 5.38, np.deg2rad(150.0)],
            [1.82, 5.20, np.deg2rad(-166.0)],
            [0.60, 4.20, np.deg2rad(-126.0)],
            [0.08, 2.52, np.deg2rad(-96.0)],
        ],
        dtype=float,
    )

    trayectoria_b = np.array(
        [
            [7.00, -1.00, np.deg2rad(168.0)],
            [5.25, -0.18, np.deg2rad(158.0)],
            [3.00, 0.80, np.deg2rad(142.0)],
            [3.72, 1.92, np.deg2rad(112.0)],
            [4.48, 3.05, np.deg2rad(86.0)],
            [4.40, 4.60, np.deg2rad(76.0)],
            [3.52, 5.18, np.deg2rad(161.0)],
            [1.92, 5.37, np.deg2rad(-171.0)],
            [0.60, 4.20, np.deg2rad(-108.0)],
            [-0.28, 2.82, np.deg2rad(-96.0)],
        ],
        dtype=float,
    )

    return (
        validar_trayectoria(trayectoria_a, NUM_POSES_A, "trayectoria A real"),
        validar_trayectoria(trayectoria_b, NUM_POSES_B, "trayectoria B real"),
    )
```

#### Expresión en los marcos locales

Expresa cada trayectoria en el marco de su primera pose.

```python
def expresar_trayectorias_en_marcos_locales(trayectoria_a_global, trayectoria_b_global):
    """Expresa cada trayectoria en el marco de su primera pose."""

    trayectoria_a_global = validar_trayectoria(trayectoria_a_global, NUM_POSES_A)
    trayectoria_b_global = validar_trayectoria(trayectoria_b_global, NUM_POSES_B)

    transformacion_global_a = trayectoria_a_global[0]
    transformacion_global_b = trayectoria_b_global[0]

    trayectoria_a_local = transformar_trayectoria(
        trayectoria_a_global,
        invertir_pose_se2(transformacion_global_a),
    )
    trayectoria_b_local = transformar_trayectoria(
        trayectoria_b_global,
        invertir_pose_se2(transformacion_global_b),
    )

    transformacion_a_b = calcular_movimiento_relativo(
        transformacion_global_a,
        transformacion_global_b,
    )

    return {
        "trajectory_a_local": trayectoria_a_local,
        "trajectory_b_local": trayectoria_b_local,
        "transform_a_b_true": transformacion_a_b,
        "transform_global_a": transformacion_global_a,
        "transform_global_b": transformacion_global_b,
    }
```

#### Mediciones de odometría con deriva

Crea odometrías con sesgo determinista para un robot.

```python
def crear_mediciones_odometria(trayectoria_local, robot):
    """Crea odometrías con sesgo determinista para un robot."""

    trayectoria_local = validar_trayectoria(trayectoria_local)
    robot = str(robot).upper()
    if robot not in {"A", "B"}:
        raise ValueError("El robot debe ser A o B.")

    mediciones = []
    for indice in range(len(trayectoria_local) - 1):
        verdadera = calcular_movimiento_relativo(
            trayectoria_local[indice], trayectoria_local[indice + 1]
        )
        signo = 1.0 if robot == "A" else -1.0
        ruido = np.array(
            [
                signo * (0.012 + 0.004 * (indice % 3)),
                0.010 * np.sin(0.9 * indice + (0.2 if robot == "B" else 0.0)),
                np.deg2rad(signo * (0.22 + 0.05 * (indice % 4))),
            ],
            dtype=float,
        )
        medicion = verdadera + ruido
        medicion[2] = float(normalizar_angulo(medicion[2]))
        mediciones.append(medicion)

    return np.asarray(mediciones, dtype=float)
```

#### Integración de la odometría

Integra una secuencia de odometrías para obtener una trayectoria inicial.

```python
def integrar_odometria(mediciones, pose_inicial=None):
    """Integra una secuencia de odometrías para obtener una trayectoria inicial."""

    mediciones = np.asarray(mediciones, dtype=float)
    if mediciones.ndim != 2 or mediciones.shape[1] != 3:
        raise ValueError("Las odometrías deben tener forma (N-1, 3).")
    pose = np.zeros(3, dtype=float) if pose_inicial is None else validar_pose(pose_inicial)
    trayectoria = [pose.copy()]
    for medicion in mediciones:
        pose = componer_poses_se2(pose, medicion)
        trayectoria.append(pose.copy())
    return validar_trayectoria(np.asarray(trayectoria, dtype=float))
```

### 6.8.45.3. Lugares comunes, alineación y RANSAC


La apariencia genera cuatro candidatos. La geometría rígida y RANSAC conservan los tres encuentros correctos y rechazan el alias perceptual.

#### Creación de lugares compartidos

Crea tres correspondencias correctas y un alias perceptual falso.

```python
def crear_lugares_compartidos(trayectoria_a_local, trayectoria_b_local):
    """Crea tres correspondencias correctas y un alias perceptual falso."""

    trayectoria_a_local = validar_trayectoria(trayectoria_a_local)
    trayectoria_b_local = validar_trayectoria(trayectoria_b_local)

    especificaciones = [
        ("c0", 2, 2, True, 0.13),
        ("c1", 5, 5, True, 0.16),
        ("c2", 8, 8, True, 0.18),
        ("c3", 1, 7, False, 0.11),
    ]

    lugares = []
    for nombre, indice_a, indice_b, correcto, distancia_descriptor in especificaciones:
        ruido_a = np.array(
            [0.025 * np.sin(indice_a + 0.4), 0.020 * np.cos(indice_a + 0.2)]
        )
        ruido_b = np.array(
            [0.022 * np.cos(indice_b + 0.3), -0.018 * np.sin(indice_b + 0.5)]
        )
        lugares.append(
            {
                "name": nombre,
                "pose_a": f"A_x{indice_a}",
                "pose_b": f"B_x{indice_b}",
                "index_a": indice_a,
                "index_b": indice_b,
                "point_a": trayectoria_a_local[indice_a, :2] + ruido_a,
                "point_b": trayectoria_b_local[indice_b, :2] + ruido_b,
                "descriptor_distance": float(distancia_descriptor),
                "is_true": bool(correcto),
            }
        )
    return lugares
```

#### Estimación rígida 2D mediante SVD

Estima la transformación que alinea puntos de B con puntos de A mediante SVD.

```python
def estimar_transformacion_rigida_2d(puntos_b, puntos_a):
    """Estima la transformación que alinea puntos de B con puntos de A mediante SVD."""

    puntos_b = np.asarray(puntos_b, dtype=float)
    puntos_a = np.asarray(puntos_a, dtype=float)
    if puntos_b.shape != puntos_a.shape or puntos_b.ndim != 2 or puntos_b.shape[1] != 2:
        raise ValueError("Los conjuntos de puntos deben tener la misma forma (N, 2).")
    if len(puntos_a) < 2:
        raise ValueError("Se necesitan al menos dos correspondencias.")

    centro_b = np.mean(puntos_b, axis=0)
    centro_a = np.mean(puntos_a, axis=0)
    qb = puntos_b - centro_b
    qa = puntos_a - centro_a
    h = qb.T @ qa
    u, _, vt = np.linalg.svd(h)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1, :] *= -1.0
        rotacion = vt.T @ u.T
    traslacion = centro_a - rotacion @ centro_b
    angulo = atan2(rotacion[1, 0], rotacion[0, 0])
    return validar_pose([traslacion[0], traslacion[1], angulo])
```

#### Aplicación de la transformación a puntos

Aplica una transformación SE(2) a un conjunto de puntos 2D.

```python
def aplicar_transformacion_puntos(puntos, transformacion):
    """Aplica una transformación SE(2) a un conjunto de puntos 2D."""

    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    transformacion = validar_pose(transformacion)
    return (rotacion_2d(transformacion[2]) @ puntos.T).T + transformacion[:2]
```

#### Verificación inter-robot mediante RANSAC

Verifica correspondencias inter-robot probando todas las muestras mínimas.

```python
def verificar_transformacion_ransac(lugares, umbral=UMBRAL_RANSAC):
    """Verifica correspondencias inter-robot probando todas las muestras mínimas."""

    if len(lugares) < 2:
        raise ValueError("RANSAC necesita al menos dos correspondencias.")

    puntos_a = np.vstack([lugar["point_a"] for lugar in lugares])
    puntos_b = np.vstack([lugar["point_b"] for lugar in lugares])
    historial = []
    mejor = None

    for indice_hipotesis, muestra in enumerate(combinations(range(len(lugares)), 2)):
        transformacion = estimar_transformacion_rigida_2d(
            puntos_b[list(muestra)], puntos_a[list(muestra)]
        )
        transformados = aplicar_transformacion_puntos(puntos_b, transformacion)
        errores = np.linalg.norm(transformados - puntos_a, axis=1)
        inliers = errores <= float(umbral)
        numero_inliers = int(np.sum(inliers))
        rmse = (
            float(np.sqrt(np.mean(errores[inliers] ** 2)))
            if numero_inliers > 0
            else float("inf")
        )
        entrada = {
            "hypothesis": indice_hipotesis,
            "sample": tuple(int(v) for v in muestra),
            "transform": transformacion,
            "errors": errores,
            "inliers": inliers,
            "inlier_count": numero_inliers,
            "rmse": rmse,
        }
        historial.append(entrada)
        criterio = (-numero_inliers, rmse, muestra)
        if mejor is None or criterio < mejor[0]:
            mejor = (criterio, entrada)

    mejor_entrada = mejor[1]
    inliers_iniciales = mejor_entrada["inliers"]
    if int(np.sum(inliers_iniciales)) >= 2:
        refinada = estimar_transformacion_rigida_2d(
            puntos_b[inliers_iniciales], puntos_a[inliers_iniciales]
        )
    else:
        refinada = mejor_entrada["transform"]

    transformados = aplicar_transformacion_puntos(puntos_b, refinada)
    errores = np.linalg.norm(transformados - puntos_a, axis=1)
    inliers = errores <= float(umbral)
    numero_inliers = int(np.sum(inliers))
    rmse = (
        float(np.sqrt(np.mean(errores[inliers] ** 2)))
        if numero_inliers > 0
        else float("inf")
    )

    return {
        "transform": refinada,
        "errors": errores,
        "inliers": inliers,
        "outliers": ~inliers,
        "inlier_count": numero_inliers,
        "outlier_count": int(len(lugares) - numero_inliers),
        "inlier_ratio": float(numero_inliers / len(lugares)),
        "rmse": rmse,
        "accepted": bool(numero_inliers >= MIN_INLIERS_RANSAC),
        "history": historial,
        "threshold": float(umbral),
    }
```

#### Creación de restricciones inter-robot válidas

Crea mediciones pose-pose para los lugares verificados como inliers.

```python
def crear_mediciones_inter_robot(trayectoria_a_global, trayectoria_b_global, lugares, ransac):
    """Crea mediciones pose-pose para los lugares verificados como inliers."""

    trayectoria_a_global = validar_trayectoria(trayectoria_a_global)
    trayectoria_b_global = validar_trayectoria(trayectoria_b_global)
    mediciones = []

    for indice, lugar in enumerate(lugares):
        if not bool(ransac["inliers"][indice]):
            continue
        ia = lugar["index_a"]
        ib = lugar["index_b"]
        verdadera = calcular_movimiento_relativo(
            trayectoria_a_global[ia], trayectoria_b_global[ib]
        )
        ruido = np.array(
            [
                0.018 * np.cos(indice + 0.4),
                0.014 * np.sin(indice + 0.8),
                np.deg2rad(0.28 * np.cos(indice + 0.2)),
            ],
            dtype=float,
        )
        medicion = verdadera + ruido
        medicion[2] = float(normalizar_angulo(medicion[2]))
        mediciones.append(
            {
                "factor_name": f"inter_{lugar['name']}",
                "node_i": lugar["pose_a"],
                "node_j": lugar["pose_b"],
                "measurement": medicion,
                "is_false": False,
                "candidate_name": lugar["name"],
            }
        )

    return mediciones
```

#### Creación de una restricción falsa

Construye la falsa restricción que habría producido el alias rechazado.

```python
def crear_medicion_inter_robot_falsa(trayectoria_a_global, trayectoria_b_global, lugar_falso):
    """Construye la falsa restricción que habría producido el alias rechazado."""

    ia = lugar_falso["index_a"]
    ib = lugar_falso["index_b"]
    # La medición falsa imita una coincidencia de lugar: traslación casi nula.
    medicion = np.array([0.10, -0.08, np.deg2rad(3.0)], dtype=float)
    verdadera = calcular_movimiento_relativo(
        trayectoria_a_global[ia], trayectoria_b_global[ib]
    )
    return {
        "factor_name": "inter_falsa_c3",
        "node_i": lugar_falso["pose_a"],
        "node_j": lugar_falso["pose_b"],
        "measurement": medicion,
        "true_relative": verdadera,
        "is_false": True,
        "candidate_name": lugar_falso["name"],
    }
```

### 6.8.45.4. Creación de los grafos locales y del grafo global


Cada pose utiliza un identificador que incluye el robot:

```text
A_x0, A_x1, ...

B_x0, B_x1, ...
```

Los grafos locales se fusionan y las restricciones inter-robot convierten las dos componentes en una sola.

#### Creación de los grafos locales

Crea los dos pose graphs locales antes de la fusión.

```python
def crear_grafos_locales(trayectoria_a_inicial, trayectoria_b_inicial, odometria_a, odometria_b):
    """Crea los dos pose graphs locales antes de la fusión."""

    grafo_a = nx.Graph(robot="A", frame="W_A")
    grafo_b = nx.Graph(robot="B", frame="W_B")

    for indice, pose in enumerate(validar_trayectoria(trayectoria_a_inicial)):
        grafo_a.add_node(f"A_x{indice}", estimate=pose.copy(), robot="A", index=indice)
    for indice, pose in enumerate(validar_trayectoria(trayectoria_b_inicial)):
        grafo_b.add_node(f"B_x{indice}", estimate=pose.copy(), robot="B", index=indice)

    for indice, medicion in enumerate(np.asarray(odometria_a, dtype=float)):
        grafo_a.add_edge(
            f"A_x{indice}", f"A_x{indice + 1}",
            measurement=medicion.copy(), factor_type="odometry"
        )
    for indice, medicion in enumerate(np.asarray(odometria_b, dtype=float)):
        grafo_b.add_edge(
            f"B_x{indice}", f"B_x{indice + 1}",
            measurement=medicion.copy(), factor_type="odometry"
        )

    return grafo_a, grafo_b
```

#### Fusión en un grafo global

Fusiona ambos pose graphs y añade las restricciones inter-robot aceptadas.

```python
def crear_grafo_global(trayectoria_a_inicial, trayectoria_b_alineada, odometria_a, odometria_b, mediciones_inter):
    """Fusiona ambos pose graphs y añade las restricciones inter-robot aceptadas."""

    grafo = nx.Graph(name="SLAM multi-robot")
    factores = {}
    orden_factores = []

    for robot, trayectoria in (("A", trayectoria_a_inicial), ("B", trayectoria_b_alineada)):
        for indice, pose in enumerate(validar_trayectoria(trayectoria)):
            nombre = f"{robot}_x{indice}"
            grafo.add_node(nombre, estimate=pose.copy(), robot=robot, index=indice)

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    prior = {
        "factor_name": "prior_A_x0",
        "factor_type": "prior",
        "variables": ("A_x0",),
        "measurement": np.zeros(3, dtype=float),
        "covariance": cov_prior,
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
        "is_inter_robot": False,
        "is_false": False,
    }
    factores[prior["factor_name"]] = prior
    orden_factores.append(prior["factor_name"])

    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)
    info_odom = calcular_matriz_informacion(cov_odom)
    for robot, odometria in (("A", odometria_a), ("B", odometria_b)):
        for indice, medicion in enumerate(np.asarray(odometria, dtype=float)):
            nombre = f"odom_{robot}_{indice}_{indice + 1}"
            factor = {
                "factor_name": nombre,
                "factor_type": "odometry",
                "variables": (f"{robot}_x{indice}", f"{robot}_x{indice + 1}"),
                "measurement": medicion.copy(),
                "covariance": cov_odom.copy(),
                "information": info_odom.copy(),
                "robust_kernel": None,
                "is_inter_robot": False,
                "is_false": False,
            }
            factores[nombre] = factor
            orden_factores.append(nombre)
            grafo.add_edge(*factor["variables"], factor_name=nombre, factor_type="odometry")

    cov_inter = crear_covarianza_diagonal(SIGMAS_INTER_ROBOT)
    info_inter = calcular_matriz_informacion(cov_inter)
    for especificacion in mediciones_inter:
        nombre = especificacion["factor_name"]
        factor = {
            "factor_name": nombre,
            "factor_type": "inter_robot",
            "variables": (especificacion["node_i"], especificacion["node_j"]),
            "measurement": especificacion["measurement"].copy(),
            "covariance": cov_inter.copy(),
            "information": info_inter.copy(),
            "robust_kernel": {"type": "huber", "delta": DELTA_HUBER},
            "is_inter_robot": True,
            "is_false": False,
            "candidate_name": especificacion["candidate_name"],
        }
        factores[nombre] = factor
        orden_factores.append(nombre)
        grafo.add_edge(*factor["variables"], factor_name=nombre, factor_type="inter_robot")

    grafo.graph["factors"] = factores
    grafo.graph["factor_order"] = orden_factores
    grafo.graph["node_order"] = [
        *(f"A_x{i}" for i in range(NUM_POSES_A)),
        *(f"B_x{i}" for i in range(NUM_POSES_B)),
    ]
    grafo.graph["state_dimension"] = 3 * (NUM_POSES_A + NUM_POSES_B)
    return grafo
```

#### Extracción del estado global

Extrae las poses del grafo en el orden global de nodos.

```python
def obtener_estimaciones(grafo):
    """Extrae las poses del grafo en el orden global de nodos."""

    return np.vstack(
        [grafo.nodes[nombre]["estimate"] for nombre in grafo.graph["node_order"]]
    )
```

#### Actualización de las estimaciones

Actualiza las estimaciones almacenadas en los nodos.

```python
def actualizar_estimaciones_grafo(grafo, estimaciones):
    """Actualiza las estimaciones almacenadas en los nodos."""

    estimaciones = validar_trayectoria(
        estimaciones, len(grafo.graph["node_order"]), "estimaciones"
    )
    for nombre, pose in zip(grafo.graph["node_order"], estimaciones):
        grafo.nodes[nombre]["estimate"] = pose.copy()
```

### 6.8.45.5. Residuos, robustez y sistema lineal global


El sistema conjunto utiliza:

```math
H
=
J^T\Omega_{\mathrm{ef}}J
```

```math
g
=
J^T\Omega_{\mathrm{ef}}e
```

Para los factores inter-robot:

```math
\Omega_{\mathrm{ef}}
=
w\Omega
```

#### Residuo del prior

Calcula el residuo de un prior absoluto.

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el residuo de un prior absoluto."""

    residuo = validar_pose(pose) - validar_pose(medicion)
    residuo[2] = float(normalizar_angulo(residuo[2]))
    return residuo
```

#### Residuo pose-pose

Calcula el residuo de un factor pose-pose.

```python
def calcular_residuo_relativo(pose_i, pose_j, medicion):
    """Calcula el residuo de un factor pose-pose."""

    prediccion = calcular_movimiento_relativo(pose_i, pose_j)
    residuo = prediccion - validar_pose(medicion)
    residuo[2] = float(normalizar_angulo(residuo[2]))
    return residuo
```

#### Residuo de cualquier factor

Evalúa el residuo de cualquier factor del grafo multi-robot.

```python
def calcular_residuo_factor(factor, poses):
    """Evalúa el residuo de cualquier factor del grafo multi-robot."""

    if factor["factor_type"] == "prior":
        return calcular_residuo_prior(poses[factor["variables"][0]], factor["measurement"])
    i, j = factor["variables"]
    return calcular_residuo_relativo(poses[i], poses[j], factor["measurement"])
```

#### Jacobianos numéricos de un factor

Calcula jacobianos centrales respecto a las poses del factor.

```python
def calcular_jacobianos_numericos_factor(factor, poses, epsilon=EPSILON_JACOBIANO):
    """Calcula jacobianos centrales respecto a las poses del factor."""

    jacobianos = {}
    for nombre in factor["variables"]:
        jacobiano = np.zeros((3, 3), dtype=float)
        for columna in range(3):
            incremento = np.zeros(3, dtype=float)
            incremento[columna] = epsilon
            poses_mas = {clave: valor.copy() for clave, valor in poses.items()}
            poses_menos = {clave: valor.copy() for clave, valor in poses.items()}
            poses_mas[nombre] = aplicar_incremento_local(poses_mas[nombre], incremento)
            poses_menos[nombre] = aplicar_incremento_local(poses_menos[nombre], -incremento)
            r_mas = calcular_residuo_factor(factor, poses_mas)
            r_menos = calcular_residuo_factor(factor, poses_menos)
            diferencia = r_mas - r_menos
            diferencia[2] = float(normalizar_angulo(diferencia[2]))
            jacobiano[:, columna] = diferencia / (2.0 * epsilon)
        jacobianos[nombre] = jacobiano
    return jacobianos
```

#### Norma de Mahalanobis

Calcula la norma de Mahalanobis de un residuo.

```python
def calcular_norma_mahalanobis(residuo, informacion):
    """Calcula la norma de Mahalanobis de un residuo."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    valor = float(residuo.T @ informacion @ residuo)
    return float(np.sqrt(max(valor, 0.0)))
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber.

```python
def calcular_peso_huber(norma, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber."""

    norma = float(abs(norma))
    if norma <= float(delta) or norma <= 1e-15:
        return 1.0
    return float(delta / norma)
```

#### Coste de Huber

Calcula la pérdida de Huber para una norma no negativa.

```python
def calcular_coste_huber(norma, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber para una norma no negativa."""

    norma = float(abs(norma))
    delta = float(delta)
    if norma <= delta:
        return 0.5 * norma**2
    return delta * (norma - 0.5 * delta)
```

#### Ensamblaje del sistema multi-robot

Ensambla residuo, Jacobiano, Hessiana, gradiente y costes del grafo.

```python
def ensamblar_sistema_global(grafo, estimaciones, robusto=True):
    """Ensambla residuo, Jacobiano, Hessiana, gradiente y costes del grafo."""

    estimaciones = validar_trayectoria(
        estimaciones, len(grafo.graph["node_order"]), "estimaciones"
    )
    nombres = grafo.graph["node_order"]
    indices = {nombre: 3 * indice for indice, nombre in enumerate(nombres)}
    poses = {nombre: estimaciones[indice].copy() for indice, nombre in enumerate(nombres)}
    filas = 3 * len(grafo.graph["factor_order"])
    columnas = 3 * len(nombres)
    residuo_global = np.zeros(filas, dtype=float)
    jacobiano_global = np.zeros((filas, columnas), dtype=float)
    informacion_global = np.zeros((filas, filas), dtype=float)
    pesos = {}
    mahalanobis = {}
    coste_por_tipo = {"prior": 0.0, "odometry": 0.0, "inter_robot": 0.0}
    coste_total = 0.0

    for indice_factor, nombre_factor in enumerate(grafo.graph["factor_order"]):
        factor = grafo.graph["factors"][nombre_factor]
        residuo = calcular_residuo_factor(factor, poses)
        jacobianos = calcular_jacobianos_numericos_factor(factor, poses)
        norma = calcular_norma_mahalanobis(residuo, factor["information"])
        kernel = factor.get("robust_kernel")
        peso = 1.0
        if robusto and kernel is not None and kernel.get("type") == "huber":
            peso = calcular_peso_huber(norma, kernel.get("delta", DELTA_HUBER))
            coste_factor = calcular_coste_huber(norma, kernel.get("delta", DELTA_HUBER))
        else:
            coste_factor = 0.5 * norma**2

        fila = slice(3 * indice_factor, 3 * indice_factor + 3)
        residuo_global[fila] = residuo
        informacion_global[fila, fila] = peso * factor["information"]
        for nombre_variable, jacobiano in jacobianos.items():
            columna = slice(indices[nombre_variable], indices[nombre_variable] + 3)
            jacobiano_global[fila, columna] = jacobiano

        pesos[nombre_factor] = float(peso)
        mahalanobis[nombre_factor] = float(norma)
        coste_por_tipo[factor["factor_type"]] += float(coste_factor)
        coste_total += float(coste_factor)

    hessiana = jacobiano_global.T @ informacion_global @ jacobiano_global
    gradiente = jacobiano_global.T @ informacion_global @ residuo_global

    return {
        "residual": residuo_global,
        "jacobian": jacobiano_global,
        "information": informacion_global,
        "hessian": hessiana,
        "gradient": gradiente,
        "weights": pesos,
        "mahalanobis": mahalanobis,
        "cost": float(coste_total),
        "cost_by_type": coste_por_tipo,
    }
```

#### Actualización del estado conjunto

Aplica un vector de incrementos locales a todas las poses.

```python
def aplicar_incremento_global(estimaciones, incremento):
    """Aplica un vector de incrementos locales a todas las poses."""

    estimaciones = validar_trayectoria(estimaciones)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3 * len(estimaciones),):
        raise ValueError("El incremento global tiene una dimensión incorrecta.")
    actualizadas = []
    for indice, pose in enumerate(estimaciones):
        actualizadas.append(
            aplicar_incremento_local(pose, incremento[3 * indice:3 * indice + 3])
        )
    return validar_trayectoria(np.asarray(actualizadas, dtype=float))
```

### 6.8.45.6. Métricas, optimización y resultado completo


La transformación inicial coloca aproximadamente el mapa B en el marco de A.

La optimización posterior corrige las poses de ambos robots y distribuye los errores entre odometría y restricciones inter-robot.

#### Métricas de las dos trayectorias

Calcula RMSE global y métricas separadas para ambos robots.

```python
def calcular_metricas_multi_robot(estimaciones, trayectoria_a_real, trayectoria_b_real):
    """Calcula RMSE global y métricas separadas para ambos robots."""

    estimaciones = validar_trayectoria(
        estimaciones, NUM_POSES_A + NUM_POSES_B, "estimaciones"
    )
    real = np.vstack(
        [validar_trayectoria(trayectoria_a_real), validar_trayectoria(trayectoria_b_real)]
    )
    error_posicion = np.linalg.norm(estimaciones[:, :2] - real[:, :2], axis=1)
    error_angular = normalizar_angulo(estimaciones[:, 2] - real[:, 2])
    error_a = error_posicion[:NUM_POSES_A]
    error_b = error_posicion[NUM_POSES_A:]
    ang_a = error_angular[:NUM_POSES_A]
    ang_b = error_angular[NUM_POSES_A:]
    return {
        "position_rmse": float(np.sqrt(np.mean(error_posicion**2))),
        "position_rmse_a": float(np.sqrt(np.mean(error_a**2))),
        "position_rmse_b": float(np.sqrt(np.mean(error_b**2))),
        "position_max": float(np.max(error_posicion)),
        "orientation_rmse_deg": float(np.rad2deg(np.sqrt(np.mean(error_angular**2)))),
        "orientation_rmse_a_deg": float(np.rad2deg(np.sqrt(np.mean(ang_a**2)))),
        "orientation_rmse_b_deg": float(np.rad2deg(np.sqrt(np.mean(ang_b**2)))),
    }
```

#### Error de la transformación entre mapas

Compara una transformación estimada con la transformación real.

```python
def calcular_error_transformacion(transformacion_estimada, transformacion_real):
    """Compara una transformación estimada con la transformación real."""

    error = calcular_movimiento_relativo(transformacion_real, transformacion_estimada)
    return {
        "translation": float(np.linalg.norm(error[:2])),
        "angle_deg": float(abs(np.rad2deg(normalizar_angulo(error[2])))),
        "relative_error": error,
    }
```

#### Optimización conjunta con Levenberg-Marquardt

Optimiza el pose graph global mediante Levenberg-Marquardt robusto.

```python
def optimizar_grafo_multi_robot(grafo, estimaciones_iniciales, trayectoria_a_real, trayectoria_b_real):
    """Optimiza el pose graph global mediante Levenberg-Marquardt robusto."""

    estimaciones = validar_trayectoria(
        estimaciones_iniciales, NUM_POSES_A + NUM_POSES_B, "estimaciones iniciales"
    )
    damping = DAMPING_INICIAL
    historial = []
    convergio = False

    for iteracion in range(MAX_ITERACIONES_LM):
        sistema_antes = ensamblar_sistema_global(grafo, estimaciones, robusto=True)
        h = sistema_antes["hessian"]
        g = sistema_antes["gradient"]
        diagonal = np.maximum(np.diag(h), 1e-9)
        aceptado = False
        estimaciones_candidatas = estimaciones.copy()
        sistema_despues = sistema_antes
        incremento = np.zeros(3 * len(estimaciones), dtype=float)

        for _ in range(12):
            h_lm = h + damping * np.diag(diagonal)
            try:
                incremento = np.linalg.solve(h_lm, -g)
            except np.linalg.LinAlgError:
                incremento = np.linalg.lstsq(h_lm, -g, rcond=None)[0]
            estimaciones_candidatas = aplicar_incremento_global(estimaciones, incremento)
            sistema_despues = ensamblar_sistema_global(
                grafo, estimaciones_candidatas, robusto=True
            )
            if sistema_despues["cost"] < sistema_antes["cost"]:
                aceptado = True
                break
            damping *= 8.0

        metricas_antes = calcular_metricas_multi_robot(
            estimaciones, trayectoria_a_real, trayectoria_b_real
        )
        metricas_despues = calcular_metricas_multi_robot(
            estimaciones_candidatas, trayectoria_a_real, trayectoria_b_real
        )
        transformacion_b_antes = estimaciones[NUM_POSES_A]
        transformacion_b_despues = estimaciones_candidatas[NUM_POSES_A]

        historial.append(
            {
                "iteration": iteracion,
                "accepted": aceptado,
                "cost_before": sistema_antes["cost"],
                "cost_after": sistema_despues["cost"],
                "damping_before": damping,
                "damping_after": damping * 0.35 if aceptado else damping,
                "step_norm": float(np.linalg.norm(incremento)),
                "estimates_before": estimaciones.copy(),
                "estimates_after": estimaciones_candidatas.copy(),
                "metrics_before": metricas_antes,
                "metrics_after": metricas_despues,
                "transform_b_before": transformacion_b_antes.copy(),
                "transform_b_after": transformacion_b_despues.copy(),
                "weights_after": dict(sistema_despues["weights"]),
                "mahalanobis_after": dict(sistema_despues["mahalanobis"]),
            }
        )

        if not aceptado:
            break

        estimaciones = estimaciones_candidatas
        damping = max(damping * 0.35, 1e-9)
        if np.linalg.norm(incremento) < TOLERANCIA_PASO:
            convergio = True
            break

    sistema_final = ensamblar_sistema_global(grafo, estimaciones, robusto=True)
    if historial and historial[-1]["accepted"]:
        convergio = convergio or historial[-1]["step_norm"] < 1e-6

    return {
        "estimates": estimaciones,
        "history": historial,
        "iterations": len(historial),
        "converged": bool(convergio),
        "final_system": sistema_final,
    }
```

#### Análisis de la restricción inter-robot falsa

Evalúa el outlier que habría creado el alias perceptual rechazado.

```python
def analizar_restriccion_falsa(grafo, estimaciones, especificacion_falsa):
    """Evalúa el outlier que habría creado el alias perceptual rechazado."""

    cov = crear_covarianza_diagonal(SIGMAS_INTER_ROBOT_FALSA)
    factor = {
        "factor_name": especificacion_falsa["factor_name"],
        "factor_type": "inter_robot",
        "variables": (especificacion_falsa["node_i"], especificacion_falsa["node_j"]),
        "measurement": especificacion_falsa["measurement"],
        "covariance": cov,
        "information": calcular_matriz_informacion(cov),
        "robust_kernel": {"type": "huber", "delta": DELTA_HUBER},
        "is_inter_robot": True,
        "is_false": True,
    }
    poses = {
        nombre: estimaciones[indice].copy()
        for indice, nombre in enumerate(grafo.graph["node_order"])
    }
    residuo = calcular_residuo_factor(factor, poses)
    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    return {
        "factor": factor,
        "residual": residuo,
        "mahalanobis": norma,
        "huber_weight": calcular_peso_huber(norma, DELTA_HUBER),
        "quadratic_cost": 0.5 * norma**2,
        "robust_cost": calcular_coste_huber(norma, DELTA_HUBER),
    }
```

#### Construcción del resultado completo

Construye el escenario, verifica encuentros, fusiona grafos y optimiza.

```python
def crear_resultado_multi_robot_slam():
    """Construye el escenario, verifica encuentros, fusiona grafos y optimiza."""

    trayectoria_a_global, trayectoria_b_global = crear_trayectorias_globales_reales()
    locales = expresar_trayectorias_en_marcos_locales(
        trayectoria_a_global, trayectoria_b_global
    )
    trayectoria_a_local_real = locales["trajectory_a_local"]
    trayectoria_b_local_real = locales["trajectory_b_local"]
    transformacion_real = locales["transform_a_b_true"]

    odometria_a = crear_mediciones_odometria(trayectoria_a_local_real, "A")
    odometria_b = crear_mediciones_odometria(trayectoria_b_local_real, "B")
    trayectoria_a_local_inicial = integrar_odometria(odometria_a)
    trayectoria_b_local_inicial = integrar_odometria(odometria_b)

    grafo_a, grafo_b = crear_grafos_locales(
        trayectoria_a_local_inicial,
        trayectoria_b_local_inicial,
        odometria_a,
        odometria_b,
    )

    lugares = crear_lugares_compartidos(
        trayectoria_a_local_inicial, trayectoria_b_local_inicial
    )
    ransac = verificar_transformacion_ransac(lugares)
    transformacion_inicial = ransac["transform"]
    trayectoria_b_alineada_inicial = transformar_trayectoria(
        trayectoria_b_local_inicial, transformacion_inicial
    )
    trayectoria_a_global_inicial = transformar_trayectoria(
        trayectoria_a_local_inicial, locales["transform_global_a"]
    )

    mediciones_inter = crear_mediciones_inter_robot(
        trayectoria_a_global, trayectoria_b_global, lugares, ransac
    )
    lugar_falso = next(lugar for lugar in lugares if not lugar["is_true"])
    medicion_falsa = crear_medicion_inter_robot_falsa(
        trayectoria_a_global, trayectoria_b_global, lugar_falso
    )

    grafo_global = crear_grafo_global(
        trayectoria_a_global_inicial,
        trayectoria_b_alineada_inicial,
        odometria_a,
        odometria_b,
        mediciones_inter,
    )
    estimaciones_iniciales = obtener_estimaciones(grafo_global)
    metricas_iniciales = calcular_metricas_multi_robot(
        estimaciones_iniciales, trayectoria_a_global, trayectoria_b_global
    )
    error_transformacion_inicial = calcular_error_transformacion(
        transformacion_inicial, transformacion_real
    )

    optimizacion = optimizar_grafo_multi_robot(
        grafo_global,
        estimaciones_iniciales,
        trayectoria_a_global,
        trayectoria_b_global,
    )
    estimaciones_finales = optimizacion["estimates"]
    actualizar_estimaciones_grafo(grafo_global, estimaciones_finales)
    trayectoria_a_final = estimaciones_finales[:NUM_POSES_A]
    trayectoria_b_final = estimaciones_finales[NUM_POSES_A:]
    transformacion_final = trayectoria_b_final[0]
    metricas_finales = calcular_metricas_multi_robot(
        estimaciones_finales, trayectoria_a_global, trayectoria_b_global
    )
    error_transformacion_final = calcular_error_transformacion(
        transformacion_final, transformacion_real
    )
    falsa = analizar_restriccion_falsa(
        grafo_global, estimaciones_finales, medicion_falsa
    )

    grafo_separado = nx.disjoint_union(grafo_a, grafo_b)
    componentes_antes = nx.number_connected_components(grafo_separado)
    componentes_despues = nx.number_connected_components(grafo_global)

    return {
        "true_trajectory_a_global": trayectoria_a_global,
        "true_trajectory_b_global": trayectoria_b_global,
        "true_trajectory_a_local": trayectoria_a_local_real,
        "true_trajectory_b_local": trayectoria_b_local_real,
        "initial_trajectory_a_local": trayectoria_a_local_inicial,
        "initial_trajectory_b_local": trayectoria_b_local_inicial,
        "initial_trajectory_a_global": trayectoria_a_global_inicial,
        "initial_trajectory_b_aligned": trayectoria_b_alineada_inicial,
        "optimized_trajectory_a": trayectoria_a_final,
        "optimized_trajectory_b": trayectoria_b_final,
        "transform_a_b_true": transformacion_real,
        "transform_a_b_initial": transformacion_inicial,
        "transform_a_b_final": transformacion_final,
        "transform_error_initial": error_transformacion_inicial,
        "transform_error_final": error_transformacion_final,
        "odometry_a": odometria_a,
        "odometry_b": odometria_b,
        "local_graph_a": grafo_a,
        "local_graph_b": grafo_b,
        "global_graph": grafo_global,
        "shared_places": lugares,
        "ransac": ransac,
        "inter_robot_measurements": mediciones_inter,
        "false_inter_robot_measurement": medicion_falsa,
        "false_constraint_analysis": falsa,
        "initial_estimates": estimaciones_iniciales,
        "optimized_estimates": estimaciones_finales,
        "initial_metrics": metricas_iniciales,
        "final_metrics": metricas_finales,
        "optimization": optimizacion,
        "components_before": componentes_antes,
        "components_after": componentes_despues,
        "parameters": {
            "ransac_threshold": UMBRAL_RANSAC,
            "min_ransac_inliers": MIN_INLIERS_RANSAC,
            "huber_delta": DELTA_HUBER,
            "sigmas_prior": SIGMAS_PRIOR.copy(),
            "sigmas_odometry": SIGMAS_ODOMETRIA.copy(),
            "sigmas_inter_robot": SIGMAS_INTER_ROBOT.copy(),
        },
    }
```

### 6.8.45.7. Validaciones finales


Las validaciones comprueban transformaciones, RANSAC, conectividad, dimensiones del sistema, convergencia y rechazo del candidato falso.

#### Validación de transformaciones

Valida marcos locales, transformación real y alineación estimada.

```python
def validar_transformaciones(resultado):
    """Valida marcos locales, transformación real y alineación estimada."""

    identidad = componer_poses_se2(
        resultado["transform_a_b_true"], invertir_pose_se2(resultado["transform_a_b_true"])
    )
    if not np.allclose(identidad, np.zeros(3), atol=1e-9):
        raise AssertionError("La transformación y su inversa no producen identidad.")
    b_recuperada = transformar_trayectoria(
        resultado["true_trajectory_b_local"], resultado["transform_a_b_true"]
    )
    if not np.allclose(b_recuperada, resultado["true_trajectory_b_global"], atol=1e-9):
        raise AssertionError("La transformación real no recupera el mapa global B.")
    if resultado["transform_error_initial"]["translation"] >= 0.50:
        raise AssertionError("La alineación inicial es demasiado imprecisa.")
```

#### Validación de RANSAC

Valida que RANSAC acepte las tres correspondencias correctas y rechace el alias.

```python
def validar_ransac(resultado):
    """Valida que RANSAC acepte las tres correspondencias correctas y rechace el alias."""

    ransac = resultado["ransac"]
    if ransac["inlier_count"] != 3 or ransac["outlier_count"] != 1:
        raise AssertionError("RANSAC debe producir tres inliers y un outlier.")
    for lugar, inlier in zip(resultado["shared_places"], ransac["inliers"]):
        if bool(inlier) != bool(lugar["is_true"]):
            raise AssertionError("La clasificación RANSAC no coincide con la verdad.")
    if not ransac["accepted"]:
        raise AssertionError("La transformación inter-robot debe aceptarse.")
```

#### Validación de los grafos

Valida identificadores, conectividad y factores del grafo global.

```python
def validar_grafos(resultado):
    """Valida identificadores, conectividad y factores del grafo global."""

    if resultado["components_before"] != 2:
        raise AssertionError("Antes de fusionar deben existir dos componentes.")
    if resultado["components_after"] != 1:
        raise AssertionError("Después de fusionar debe existir una componente.")
    grafo = resultado["global_graph"]
    if grafo.number_of_nodes() != NUM_POSES_A + NUM_POSES_B:
        raise AssertionError("Número incorrecto de nodos globales.")
    if len(grafo.graph["factor_order"]) != 1 + 18 + 3:
        raise AssertionError("Número incorrecto de factores globales.")
    if len(set(grafo.graph["node_order"])) != len(grafo.graph["node_order"]):
        raise AssertionError("Los identificadores globales deben ser únicos.")
    if not all(nombre.startswith(("A_x", "B_x")) for nombre in grafo.nodes):
        raise AssertionError("Cada pose debe conservar el prefijo de robot.")
```

#### Validación del sistema global

Valida dimensiones, simetría y valores finitos del sistema optimizado.

```python
def validar_sistema_global(resultado):
    """Valida dimensiones, simetría y valores finitos del sistema optimizado."""

    sistema = resultado["optimization"]["final_system"]
    dimension = 3 * (NUM_POSES_A + NUM_POSES_B)
    filas = 3 * (1 + 18 + 3)
    if sistema["jacobian"].shape != (filas, dimension):
        raise AssertionError("Forma incorrecta del Jacobiano global.")
    if sistema["hessian"].shape != (dimension, dimension):
        raise AssertionError("Forma incorrecta de la Hessiana global.")
    if not np.allclose(sistema["hessian"], sistema["hessian"].T, atol=1e-8):
        raise AssertionError("La Hessiana global debe ser simétrica.")
    for clave in ("residual", "jacobian", "information", "hessian", "gradient"):
        if not np.all(np.isfinite(sistema[clave])):
            raise AssertionError(f"El bloque {clave} contiene valores no finitos.")
```

#### Validación de la optimización

Valida convergencia y mejora de la fusión global.

```python
def validar_optimizacion(resultado):
    """Valida convergencia y mejora de la fusión global."""

    historial = resultado["optimization"]["history"]
    if not historial:
        raise AssertionError("La optimización debe registrar iteraciones.")
    if not all(entrada["cost_after"] <= entrada["cost_before"] + 1e-10 for entrada in historial if entrada["accepted"]):
        raise AssertionError("Cada paso aceptado debe reducir el coste.")
    if resultado["final_metrics"]["position_rmse"] >= resultado["initial_metrics"]["position_rmse"]:
        raise AssertionError("La optimización debe reducir el RMSE global.")
    if resultado["transform_error_final"]["translation"] >= resultado["transform_error_initial"]["translation"]:
        raise AssertionError("La transformación final debe mejorar la inicial.")
    if resultado["final_metrics"]["position_rmse"] >= 0.18:
        raise AssertionError("El RMSE final debe ser inferior a 0.18 m.")
```

#### Validación de la restricción falsa

Valida que el alias rechazado produciría un factor claramente atípico.

```python
def validar_restriccion_falsa(resultado):
    """Valida que el alias rechazado produciría un factor claramente atípico."""

    falsa = resultado["false_constraint_analysis"]
    if falsa["mahalanobis"] <= 20.0:
        raise AssertionError("La falsa restricción debe tener Mahalanobis elevado.")
    if falsa["huber_weight"] >= 0.15:
        raise AssertionError("Huber debería reducir fuertemente la falsa restricción.")
```

#### Validación y resumen final

Ejecuta todas las validaciones y devuelve un resumen numérico.

```python
def validar_resultados(resultado, estados):
    """Ejecuta todas las validaciones y devuelve un resumen numérico."""

    validar_transformaciones(resultado)
    validar_ransac(resultado)
    validar_grafos(resultado)
    validar_sistema_global(resultado)
    validar_optimizacion(resultado)
    validar_restriccion_falsa(resultado)
    if len(estados) < 70:
        raise AssertionError("La demostración debe contener al menos 70 estados.")

    return {
        "robot_count": 2,
        "pose_count_a": NUM_POSES_A,
        "pose_count_b": NUM_POSES_B,
        "local_factor_count_a": resultado["local_graph_a"].number_of_edges(),
        "local_factor_count_b": resultado["local_graph_b"].number_of_edges(),
        "inter_candidate_count": len(resultado["shared_places"]),
        "inter_accepted_count": len(resultado["inter_robot_measurements"]),
        "ransac_inliers": resultado["ransac"]["inlier_count"],
        "ransac_outliers": resultado["ransac"]["outlier_count"],
        "ransac_rmse": resultado["ransac"]["rmse"],
        "components_before": resultado["components_before"],
        "components_after": resultado["components_after"],
        "initial_transform_translation_error": resultado["transform_error_initial"]["translation"],
        "initial_transform_angle_error_deg": resultado["transform_error_initial"]["angle_deg"],
        "final_transform_translation_error": resultado["transform_error_final"]["translation"],
        "final_transform_angle_error_deg": resultado["transform_error_final"]["angle_deg"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "final_rmse": resultado["final_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_metrics"]["orientation_rmse_deg"],
        "initial_cost": resultado["optimization"]["history"][0]["cost_before"],
        "final_cost": resultado["optimization"]["final_system"]["cost"],
        "optimization_iterations": resultado["optimization"]["iterations"],
        "optimization_converged": resultado["optimization"]["converged"],
        "false_constraint_mahalanobis": resultado["false_constraint_analysis"]["mahalanobis"],
        "false_constraint_huber_weight": resultado["false_constraint_analysis"]["huber_weight"],
        "jacobian_shape": resultado["optimization"]["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["optimization"]["final_system"]["hessian"].shape,
        "state_count": len(estados),
    }
```

---

### Resultados calculados

#### Transformación entre los mapas

| Transformación | $x$ | $y$ | $\theta$ |
|---|---:|---:|---:|
| Real | `7.000000000 m` | `-1.000000000 m` | `168.000000000°` |
| Inicial mediante RANSAC | `7.091994056 m` | `-0.787864059 m` | `170.299539890°` |
| Final tras optimizar | `7.065058704 m` | `-0.818034469 m` | `169.779589922°` |

La transformación real es:

```math
T_{W_AW_B}^{\mathrm{real}}
=
\begin{bmatrix}
7.0\ \mathrm{m}\\
-1.0\ \mathrm{m}\\
168^\circ
\end{bmatrix}
```

La estimación inicial presenta:


```text
error de traslación:
0.231224055 m

error angular:
2.299539890°
```

Después de la optimización conjunta:


```text
error de traslación:
0.193246189 m

error angular:
1.779589922°
```

#### Lugares comunes

| Candidato | Pose de A | Pose de B | Punto en $W_A$ | Punto en $W_B$ | Distancia descriptor | Real |
|---|---|---|---|---|---:|:---:|
| `c0` | `A_x2` | `B_x2` | `(3.041210, 0.804217)` | `(4.244106, -0.935425)` | `0.130000` | `sí` |
| `c1` | `A_x5` | `B_x5` | `(4.377485, 4.676957)` | `(3.605827, -4.872957)` | `0.160000` | `sí` |
| `c2` | `A_x8` | `B_x8` | `(0.621108, 4.179483)` | `(7.223050, -3.813687)` | `0.180000` | `sí` |
| `c3` | `A_x1` | `B_x7` | `(1.486636, 0.187247)` | `(6.163406, -5.194652)` | `0.110000` | `no` |

El candidato falso `c3` tiene la menor distancia de descriptor:

```text
c3:
0.11
```

Por apariencia parece muy convincente.

Sin embargo, no es compatible con la transformación apoyada por los tres lugares reales.

#### Hipótesis de RANSAC

| Hipótesis | Muestra | Inliers | RMSE | Transformación estimada |
|---:|---|---:|---:|---|
| `0` | `0, 1` | `3` | `0.045704053 m` | `(7.080921859 m, -0.791009300 m, 170.170820735°)` |
| `1` | `0, 2` | `3` | `0.063350632 m` | `(7.045191218 m, -0.873606706 m, 169.656157789°)` |
| `2` | `0, 3` | `0` | `∞` | `(5.562791466 m, 5.554487579 m, -92.610499443°)` |
| `3` | `1, 2` | `3` | `0.071064640 m` | `(7.187484836 m, -0.690517809 m, 171.221860211°)` |
| `4` | `1, 3` | `0` | `∞` | `(9.582583164 m, 4.661276680 m, -115.607720300°)` |
| `5` | `2, 3` | `0` | `∞` | `(-6.709187139 m, -0.012485472 m, 49.732388976°)` |

#### Resultado de RANSAC

| Candidato | Error geométrico | Clasificación |
|---|---:|---|
| `c0` | `0.051544184 m` | `inlier` |
| `c1` | `0.057107598 m` | `inlier` |
| `c2` | `0.010881002 m` | `inlier` |
| `c3` | `5.199610926 m` | `outlier` |

```text
umbral:
0.550000 m

inliers:
3

outliers:
1

proporción de inliers:
0.750000000

RMSE de inliers:
0.044857095 m

hipótesis aceptada:
sí
```

Las tres correspondencias verdaderas son inliers.

El alias `c3` queda rechazado como outlier.

#### Restricciones inter-robot aceptadas

| Factor | Nodo A | Nodo B | Medición $\Delta x$ | Medición $\Delta y$ | Medición $\Delta\theta$ |
|---|---|---|---:|---:|---:|
| `inter_c0` | `A_x2` | `B_x2` | `0.016579098 m` | `0.010042985 m` | `120.274418642°` |
| `inter_c1` | `A_x5` | `B_x5` | `0.003059409 m` | `0.013633867 m` | `-31.898539829°` |
| `inter_c2` | `A_x8` | `B_x8` | `-0.013273087 m` | `0.004689834 m` | `17.835219687°` |

Estas tres restricciones conectan poses de robots distintos:

```text
A_x2 ↔ B_x2

A_x5 ↔ B_x5

A_x8 ↔ B_x8
```

#### Conectividad del grafo

| Fase | Componentes conexas |
|---|---:|
| Grafos locales separados | `2` |
| Grafo después de añadir factores inter-robot | `1` |

Antes de la fusión no existe ningún camino entre una pose de A y una pose de B.

Después de añadir la primera restricción inter-robot, el grafo completo queda conectado.

#### Estructura del sistema global

| Magnitud | Resultado |
|---|---:|
| Nodos | `20` |
| Aristas | `21` |
| Factores | `22` |
| Variables escalares | `60` |
| Filas del residuo | `66` |
| Forma del Jacobiano | `(66, 60)` |
| Forma de la Hessiana | `(60, 60)` |

Los 22 factores son:

```text
1 prior

9 odometrías de A

9 odometrías de B

3 restricciones inter-robot
```

#### Métricas antes y después de optimizar

| Métrica | Inicial | Final |
|---|---:|---:|
| RMSE global de posición | `0.076380542 m` | `0.065390685 m` |
| RMSE de posición de A | `0.050353036 m` | `0.038417910 m` |
| RMSE de posición de B | `0.095564356 m` | `0.084118652 m` |
| Error máximo de posición | `0.231224055 m` | `0.193246189 m` |
| RMSE angular global | `1.432035681 °` | `1.016328795 °` |
| RMSE angular de A | `1.525516306 °` | `0.960542761 °` |
| RMSE angular de B | `1.332010655 °` | `1.069208138 °` |

La optimización mejora tanto el error global como el error de cada robot.

La mejora es moderada porque la alineación inicial de RANSAC ya es razonable.

#### Historial de Levenberg-Marquardt

| Iteración | Coste antes | Coste después | Aceptada | RMSE después | RMSE angular | Error de marco | Error angular de marco | $\lambda$ | Norma del paso |
|---:|---:|---:|:---:|---:|---:|---:|---:|---:|---:|
| `1` | `0.600565650917` | `0.194397256976` | `sí` | `0.066886743 m` | `1.073555971°` | `0.198331347 m` | `1.843295687°` | `3.500000000000e-04` | `8.522344066598e-02` |
| `2` | `0.194397256976` | `0.194132422096` | `sí` | `0.065569656 m` | `1.023424917°` | `0.193866859 m` | `1.787070669°` | `1.225000000000e-04` | `1.507729307486e-02` |
| `3` | `0.194132422096` | `0.194128430668` | `sí` | `0.065400518 m` | `1.016705876°` | `0.193280101 m` | `1.779990676°` | `4.287500000000e-05` | `2.345235082126e-03` |
| `4` | `0.194128430668` | `0.194128418673` | `sí` | `0.065390882 m` | `1.016336288°` | `0.193246862 m` | `1.779597836°` | `1.500625000000e-05` | `1.350281100561e-04` |
| `5` | `0.194128418673` | `0.194128418668` | `sí` | `0.065390685 m` | `1.016328800°` | `0.193246189 m` | `1.779589926°` | `5.252187500000e-06` | `2.771526711848e-06` |
| `6` | `0.194128418668` | `0.194128418668` | `sí` | `0.065390685 m` | `1.016328795°` | `0.193246189 m` | `1.779589922°` | `7.529536000000e-03` | `1.988242227199e-09` |

```text
coste inicial:
0.600565650917

coste final:
0.194128418668

iteraciones:
6

convergencia:
sí
```

#### Peso de los factores finales

| Factor | Tipo | Mahalanobis | Peso |
|---|---|---:|---:|
| `prior_A_x0` | `prior` | `0.000000007` | `1.000000000000` |
| `odom_A_0_1` | `odometry` | `0.000000013` | `1.000000000000` |
| `odom_A_1_2` | `odometry` | `0.000000011` | `1.000000000000` |
| `odom_A_2_3` | `odometry` | `0.127679573` | `1.000000000000` |
| `odom_A_3_4` | `odometry` | `0.117752854` | `1.000000000000` |
| `odom_A_4_5` | `odometry` | `0.134416761` | `1.000000000000` |
| `odom_A_5_6` | `odometry` | `0.108725125` | `1.000000000000` |
| `odom_A_6_7` | `odometry` | `0.142289873` | `1.000000000000` |
| `odom_A_7_8` | `odometry` | `0.181661240` | `1.000000000000` |
| `odom_A_8_9` | `odometry` | `0.000000000` | `1.000000000000` |
| `odom_B_0_1` | `odometry` | `0.000000000` | `1.000000000000` |
| `odom_B_1_2` | `odometry` | `0.000000001` | `1.000000000000` |
| `odom_B_2_3` | `odometry` | `0.143143762` | `1.000000000000` |
| `odom_B_3_4` | `odometry` | `0.126548182` | `1.000000000000` |
| `odom_B_4_5` | `odometry` | `0.134958007` | `1.000000000000` |
| `odom_B_5_6` | `odometry` | `0.103310286` | `1.000000000000` |
| `odom_B_6_7` | `odometry` | `0.138844889` | `1.000000000000` |
| `odom_B_7_8` | `odometry` | `0.181293751` | `1.000000000000` |
| `odom_B_8_9` | `odometry` | `0.000000000` | `1.000000000000` |
| `inter_c0` | `inter_robot` | `0.256208550` | `1.000000000000` |
| `inter_c1` | `inter_robot` | `0.097447688` | `1.000000000000` |
| `inter_c2` | `inter_robot` | `0.286840266` | `1.000000000000` |

Las tres restricciones inter-robot aceptadas conservan peso uno.

Esto indica que son compatibles con la solución conjunta.

#### Restricción falsa hipotética

La restricción rechazada habría conectado:

```text
A_x1 ↔ B_x7
```

con una medición falsa:

```math
z_{\mathrm{falso}}
=
\begin{bmatrix}
0.10\ \mathrm{m}\\
-0.08\ \mathrm{m}\\
3^\circ
\end{bmatrix}
```

Su análisis es:

| Magnitud | Resultado |
|---|---:|
| Error residual en $x$ | `1.085673406` |
| Error residual en $y$ | `5.154175339` |
| Error residual angular | `178.379781574°` |
| Mahalanobis | `103.582129903` |
| Peso Huber hipotético | `0.024135437284` |
| Coste cuadrático | `5364.628817661` |
| Coste robusto | `255.830324758` |

El peso robusto sería pequeño:

```math
w_{\mathrm{falso}}
\approx
0.024135
```

Sin embargo, el código no añade esa arista al grafo.

La estrategia preferida es:

```text
descriptor:
propone el candidato

RANSAC:
rechaza la geometría falsa

kernel robusto:
actuaría solo como defensa adicional
```

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Robots | `2` |
| Poses de A | `10` |
| Poses de B | `10` |
| Factores locales de A | `9` |
| Factores locales de B | `9` |
| Candidatos inter-robot | `4` |
| Restricciones aceptadas | `3` |
| Inliers RANSAC | `3` |
| Outliers RANSAC | `1` |
| RMSE RANSAC | `0.044857095 m` |
| Componentes antes | `2` |
| Componentes después | `1` |
| Error inicial de traslación entre mapas | `0.231224055 m` |
| Error final de traslación entre mapas | `0.193246189 m` |
| Error angular inicial entre mapas | `2.299539890°` |
| Error angular final entre mapas | `1.779589922°` |
| RMSE global inicial | `0.076380542 m` |
| RMSE global final | `0.065390685 m` |
| RMSE angular inicial | `1.432035681°` |
| RMSE angular final | `1.016328795°` |
| Coste inicial | `0.600565650917` |
| Coste final | `0.194128418668` |
| Iteraciones | `6` |
| Convergencia | `sí` |
| Mahalanobis de la restricción falsa | `103.582129903` |
| Peso Huber de la restricción falsa | `0.024135437284` |
| Forma de $J$ | `(66, 60)` |
| Forma de $H$ | `(60, 60)` |
| Estados de la demostración | `103` |

La conclusión del código es:

```text
cada robot crea un mapa local

los mapas comienzan en marcos diferentes

los descriptores proponen lugares comunes

RANSAC estima T_WA_WB
y rechaza el alias falso

las restricciones inter-robot
conectan los dos componentes

la optimización conjunta
refina las poses de ambos robots

el robot B no cambia físicamente de lugar:
su mapa pasa a expresarse en el marco de A
```

---

### 6.8.46. Resultado visual

![SLAM multi-robot: mapas separados, lugares comunes y fusión](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/08_multi_robot_slam.png)

La imagen resume las tres fases del experimento.

#### Mapas separados

El primer panel muestra los grafos locales de A y B en sus sistemas de coordenadas independientes.

Cada trayectoria es coherente localmente, pero las coordenadas de ambos mapas todavía no pueden compararse directamente.

#### Lugares comunes y RANSAC

El segundo panel muestra las cuatro asociaciones candidatas.

Las tres correspondencias correctas apoyan una misma transformación rígida.

El candidato `c3` parece bueno por descriptor, pero queda rechazado porque su error geométrico no es compatible con los demás encuentros.

#### Mapas fusionados

El tercer panel expresa ambos mapas en el marco del robot A.

Las tres restricciones inter-robot conectan el grafo y Levenberg-Marquardt refina las dos trayectorias.

La imagen permite observar que:

```text
antes:
2 componentes conexas

después:
1 componente conexa
```

El mensaje visual principal es:

```text
los lugares comunes
relacionan los marcos locales

las restricciones inter-robot
conectan los grafos

la optimización conjunta
produce un mapa común
```

---

### 6.8.47. Vídeo o demostración visual

[08_multi_robot_slam.webm](https://github.com/user-attachments/assets/bb1654ca-a16e-4ef5-8628-e5a4ea92cbd7)

El vídeo graba toda la demostración desde la construcción de los mapas locales hasta la fusión final.

Primero aparece el robot A y se construyen progresivamente sus diez poses y nueve restricciones de odometría.

Después aparece el robot B en un sistema de coordenadas distinto y se construye su segundo pose graph.

En esta fase se muestran:

```text
robot A en W_A

robot B en W_B

dos grafos separados

dos componentes conexas
```

A continuación se presentan los cuatro candidatos de lugares comunes.

La animación destaca que `c3` tiene una distancia de descriptor pequeña y, por tanto, parece una asociación atractiva.

Después comienza RANSAC.

Se prueban las seis muestras mínimas formadas por pares de candidatos.

Cada hipótesis muestra:

```text
rotación estimada

traslación estimada

errores geométricos

inliers

outliers

RMSE
```

La mejor hipótesis obtiene:

```text
3 inliers

1 outlier

RMSE:
0.044857 m
```

El candidato falso queda rechazado.

Después se muestra la transformación inicial:

```math
\hat T_{W_AW_B}
```

El mapa B se desplaza y rota progresivamente hasta quedar expresado en el marco de A.

Este movimiento es únicamente una transformación de coordenadas:

```text
el robot B no se desplaza físicamente

cambia la representación de su mapa
```

A continuación se añaden las tres restricciones inter-robot:

```text
A_x2 ↔ B_x2

A_x5 ↔ B_x5

A_x8 ↔ B_x8
```

El contador de componentes cambia:

```text
2 → 1
```

Después comienza la optimización conjunta.

En cada iteración aparecen:

```text
coste

RMSE global

RMSE angular

error de traslación entre marcos

error angular entre marcos

damping

norma del incremento

peso de los factores inter-robot
```

El coste disminuye de:

```text
0.600566
```

a:

```text
0.194128
```

La optimización converge en seis iteraciones.

Finalmente se compara:

```text
mapas locales separados

alineación inicial de RANSAC

mapa global optimizado
```

También se muestra el encuentro falso hipotético:

```text
Mahalanobis:
103.582130

peso Huber:
0.024135

decisión real:
no añadir el factor
```

El vídeo termina mostrando simultáneamente:

```text
las dos trayectorias reales

las dos trayectorias estimadas

la transformación real

la transformación inicial

la transformación final

los inliers de RANSAC

el outlier rechazado

las restricciones inter-robot

la conectividad del grafo

las métricas antes y después
```

El mensaje final es:

```text
cada robot construye
un grafo local independiente

los lugares comunes
estiman la relación entre marcos

las restricciones inter-robot
conectan ambos grafos

la optimización conjunta
crea un mapa global coherente
```

---

### 6.8.48. Resumen rápido

- SLAM multi-robot combina mapas de varios agentes.
- Cada robot puede comenzar en un marco distinto.
- Dos mapas locales no son comparables directamente.
- Se necesita una transformación entre sistemas de coordenadas.
- Una restricción inter-robot conecta poses de robots diferentes.
- Los robots pueden encontrarse directamente.
- También pueden reconocer el mismo lugar en tiempos distintos.
- Un landmark compartido conecta indirectamente dos grafos.
- La asociación inter-robot debe verificarse geométricamente.
- Los descriptores generan candidatos.
- RANSAC estima una transformación robusta.
- En 2D la transformación tiene traslación y rotación.
- En 3D pertenece a $SE(3)$.
- En SLAM monocular puede requerirse $Sim(3)$.
- Una sola restricción completa puede alinear dos mapas.
- Varias restricciones aportan redundancia.
- La consistencia conjunta detecta contradicciones.
- Antes de fusionar existen dos componentes conexas.
- Después de una restricción válida puede existir una sola.
- Debe fijarse el gauge global.
- Puede utilizarse el marco del robot A.
- El robot B se transforma hacia el marco común.
- La alineación proporciona una inicialización.
- La optimización conjunta refina las trayectorias.
- Los priors locales deben interpretarse correctamente.
- Dos priors absolutos incompatibles causan conflicto.
- Las covarianzas deben acompañar a las restricciones.
- Una asociación falsa puede deformar ambos mapas.
- Los kernels robustos limitan su influencia.
- La robustez no sustituye la verificación.
- Los submapas reducen variables y comunicación.
- La fusión temprana corrige durante la exploración.
- La fusión tardía permite mayor autonomía.
- Una arquitectura centralizada usa un servidor.
- Una arquitectura descentralizada reparte el estado.
- Una arquitectura distribuida reparte la optimización.
- El ancho de banda condiciona qué datos se comparten.
- Los descriptores son más ligeros que las nubes densas.
- La latencia puede invalidar referencias antiguas.
- Los identificadores deben ser globalmente únicos.
- Las marcas temporales deben conservarse.
- La sincronización afecta a encuentros directos.
- Los mensajes duplicados no deben crear factores repetidos.
- La transformación debe aplicarse en el sentido correcto.
- La composición no es una suma simple.
- Deben medirse error de alineación y RMSE.
- El coste final no basta para validar la fusión.
- ROS2 puede transportar poses, mapas y restricciones.
- La visualización antes/después es esencial.
- El objetivo final es un grafo global coherente.

---

### 6.8.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducci%C3%B3n-a-slam) | Extiende SLAM de un robot a varios agentes |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Cada robot construye un pose graph local |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | Un encuentro inter-robot actúa como cierre entre grafos |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#64-landmarks-en-slam) | Los landmarks compartidos conectan mapas |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#65-error-de-observaci%C3%B3n-pose-landmark) | Permite crear factores compartidos mediante landmarks |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#66-asociaci%C3%B3n-de-datos) | Identifica lugares comunes entre robots |
| [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#67-funciones-robustas) | Atenúa restricciones inter-robot falsas |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Define nodos y factores del grafo global |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define residuos inter-robot |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Pondera transformaciones compartidas |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Refina el grafo multi-robot |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Construye el sistema global por bloques |
| Fusión de mapas | Alinea representaciones creadas por agentes diferentes |
| Transformación entre marcos | Relaciona $W_A$ y $W_B$ |
| $SE(2)$ | Modelo de transformación rígida plana |
| $SE(3)$ | Modelo de transformación rígida espacial |
| $Sim(3)$ | Añade una escala para mapas monoculares |
| RANSAC | Verifica correspondencias entre mapas |
| ICP | Alinea nubes o submapas |
| Scan matching | Estima transformaciones entre escaneos |
| Place recognition | Genera candidatos de lugares comunes |
| Loop closure inter-robot | Conecta poses de robots distintos |
| Landmarks compartidos | Crean factores comunes |
| Submapas | Reducen el tamaño del problema |
| Arquitectura centralizada | Un servidor mantiene el grafo global |
| Arquitectura descentralizada | Los robots comparten información entre pares |
| Optimización distribuida | Reparte el cálculo entre agentes |
| Consenso | Hace converger estimaciones locales |
| ROS2 | Transporta mensajes y coordina nodos robóticos |
| DDS | Capa de comunicación utilizada habitualmente por ROS2 |
| TF2 | Gestiona transformaciones entre marcos |
| Nav2 | Puede consumir mapas y poses compartidas |
| Map merge | Combina mapas de ocupación |
| Keyframes | Resumen observaciones útiles |
| Bag of words | Recupera lugares visualmente similares |
| Descriptores globales | Proponen coincidencias entre submapas |
| UWB | Puede proporcionar rangos inter-robot |
| AprilTags | Facilitan detección mutua |
| GNSS | Puede aportar un marco externo común |
| Privacy-aware SLAM | Limita la información compartida |
| Comunicación oportunista | Fusiona cuando existe enlace |
| Sistemas de enjambre | Extienden la cooperación a muchos agentes |
| Exploración cooperativa | Usa el mapa fusionado para repartir objetivos |
| Resolución de conflictos | Evita duplicidades e inconsistencias |
| Identificadores globales | Impiden colisiones entre variables |
| Sincronización temporal | Asocia mediciones a poses correctas |
| Robust kernels | Protegen frente a restricciones falsas |
| Switchable constraints | Permiten desactivar encuentros incorrectos |
| DCS | Escala dinámicamente restricciones dudosas |
| Métricas ATE y RPE | Evalúan trayectorias fusionadas |

---

### 6.8.50. Siguiente lectura recomendada

Después de comprender SLAM multi-robot, la continuidad natural es:

```text
grafo local A

grafo local B

detección de lugar común

estimación de transformación

verificación geométrica

restricción inter-robot

grafo global conectado

optimización conjunta

mapa fusionado
```

Las siguientes lecturas recomendadas son:

1. **Alineación rígida mediante SVD**  
   Para estimar rotación y traslación entre mapas.

2. **RANSAC para fusión de mapas**  
   Para rechazar correspondencias inter-robot falsas.

3. **SLAM en $SE(3)$**  
   Para extender el problema a robots aéreos y entornos tridimensionales.

4. **$Sim(3)$ y escala monocular**  
   Para fusionar mapas con escala desconocida.

5. **Optimización distribuida**  
   Para repartir el cálculo entre robots.

6. **Submapas y variables separadoras**  
   Para reducir comunicación y complejidad.

7. **ROS2, TF2 y comunicación DDS**  
   Para implementar intercambio de marcos y restricciones.

8. **Exploración cooperativa**  
   Para utilizar el mapa fusionado en planificación multi-robot.

> **Idea de continuidad:**  
> Cada robot puede construir un mapa local coherente sin conocer la posición de los demás. Cuando dos robots detectan un lugar común, estiman una transformación entre sus sistemas de coordenadas. Esa transformación se convierte en una restricción inter-robot que conecta los dos grafos. La optimización conjunta alinea las trayectorias, distribuye el error y produce un mapa común. La calidad de la fusión depende tanto de la geometría como de la asociación de datos, la incertidumbre, la robustez y la comunicación.

---

---

### Mini resumen del apartado 6

Graph SLAM combina front-end, asociaciones, factores, incertidumbre y optimización. Los cierres de bucle corrigen deriva, los landmarks añaden información, las funciones robustas limitan outliers y el caso multi-robot extiende el mismo principio a varios mapas y marcos.

---

<a id="7-herramientas-y-ejercicios"></a>

# 7. Herramientas y ejercicios

## Bibliografía y enlaces de interés

- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Documentación oficial para formular variables, factores, modelos de ruido y optimización.
- [GTSAM — Pose2 SLAM Example](https://borglab.github.io/gtsam/pose2slamexample/) — Ejemplo oficial de Pose SLAM 2D con prior, odometría y cierre de bucle.
- [Ceres Solver — Non-linear Least Squares](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html) — Tutorial oficial para problemas de mínimos cuadrados no lineales.
- [SciPy — `least_squares`](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html) — Optimizador de mínimos cuadrados útil para prototipos reproducibles en Python.
- [g2o — General Graph Optimization](https://github.com/RainerKuemmerle/g2o) — Biblioteca de optimización de grafos empleada en estimación y SLAM.

## 🧠 Mapa del apartado

```mermaid
flowchart LR
    S7["7. Herramientas y ejercicios"]
    S7 --> T["7.1. Librerías y herramientas"]
    S7 --> E["7.2. Ejercicios progresivos"]
    T --> PF["8. Proyecto Final"]
    E --> PF
```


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

Este apartado conecta esos conceptos con herramientas reales de robótica y visión por computador.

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
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Objetivo de SciPy, g2o, GTSAM y Ceres |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Modelos de ruido y blanqueado |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#5-6-optimizacion-no-lineal) | Convierte factores no lineales en sistemas locales |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Gauss-Newton, LM y regiones de confianza |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Analíticos, numéricos y automáticos |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Ejemplo principal para g2o y GTSAM |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#63-loop-closure-o-cierre-de-bucle) | ORB-SLAM3, Cartographer y RTAB-Map |
| [6.4. Landmarks](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#64-landmarks-en-slam) | GTSAM, g2o, Ceres y bundle adjustment |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#66-asociaci%C3%B3n-de-datos) | Front-end de los sistemas completos |
| [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6)#67-funciones-robustas) | Robust kernels y loss functions |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#68-slam-multi-robot) | Multi-map, Atlas y fusión de mapas |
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

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

Este subapartado convierte la teoría anterior en una secuencia de prácticas pequeñas. La intención no es repetir todo el código ya incluido en los apartados anteriores, sino usarlo como base para comprobar que el lector puede construir, medir, depurar y justificar un resultado por sí mismo.

```mermaid
flowchart LR
    A["Representar y validar"] --> B["Recorrer y buscar"]
    B --> C["Planificar"]
    C --> D["Optimizar"]
    D --> E["Añadir incertidumbre"]
    E --> F["Añadir outliers"]
    F --> G["Comparar herramientas"]
    G --> H["Preparar Proyecto Final"]
```

### 7.2.1. Ejercicio 1 — representación y validación

Construye un grafo pequeño mediante lista de adyacencia y NetworkX. Verifica número de nodos, aristas, grados y componentes conexas. El objetivo es relacionar la estructura matemática con la estructura de datos utilizada por el programa.

**Comprobaciones mínimas:** el grafo debe poder reconstruirse a partir de su lista de aristas, la conectividad debe verificarse mediante BFS/DFS y el resultado de NetworkX debe coincidir con la implementación propia.

### 7.2.2. Ejercicio 2 — BFS, DFS y componentes

Genera varios grafos con componentes separadas y compara BFS, DFS y Union-Find. Registra el orden de visita, las componentes encontradas y el coste temporal al aumentar el tamaño del grafo.

### 7.2.3. Ejercicio 3 — Dijkstra y A* sobre un mapa

Representa un mapa 2D discreto como grafo ponderado. Calcula una ruta con Dijkstra y con A* usando una heurística admisible. Compara nodos expandidos, coste final y tiempo de ejecución.

### 7.2.4. Ejercicio 4 — árboles y conectividad

Construye una red ponderada y compara Prim y Kruskal. Comprueba que ambos generan árboles de expansión mínima equivalentes en coste aunque puedan elegir aristas distintas cuando existen empates.

### 7.2.5. Ejercicio 5 — primer pose graph 2D

Genera una trayectoria cerrada, añade ruido a la odometría y representa cada pose como un vértice y cada movimiento relativo como una arista. Antes de optimizar, visualiza la deriva acumulada.

### 7.2.6. Ejercicio 6 — prior, gauge y optimización

Añade un prior a la primera pose y resuelve el problema mediante Gauss-Newton o `scipy.optimize.least_squares`. Comprueba que el sistema deja de ser indeterminado y registra la evolución del coste.

### 7.2.7. Ejercicio 7 — loop closure

Añade un cierre de bucle correcto. Compara trayectoria odométrica, trayectoria optimizada y ground truth. Mide error de cierre y RMSE de posición.

### 7.2.8. Ejercicio 8 — outlier y función robusta

Introduce de forma controlada un loop closure falso. Optimiza primero con mínimos cuadrados ordinarios y después con Huber. Muestra el peso final del factor falso y explica por qué la robustez reduce su influencia pero no sustituye una buena asociación de datos.

### 7.2.9. Ejercicio 9 — comparar implementación propia y librería

Resuelve el mismo grafo con dos back-ends, por ejemplo implementación propia/SciPy y GTSAM. Las variables, mediciones y modelos de ruido deben ser equivalentes. Compara coste, trayectoria y tiempo de ejecución.

### 7.2.10. Ejercicio 10 — preparación del Proyecto Final

Reúne los ejercicios anteriores en un único repositorio reproducible con configuración, generación de datos, optimización, métricas, tests y visualización. Esta práctica constituye la base directa del apartado **8. Proyecto Final**.

### Ideas importantes

- Un ejercicio debe tener una condición de éxito medible.
- El resultado visual ayuda a detectar errores, pero debe acompañarse de métricas.
- Las comparaciones solo son válidas si los modelos de ruido y los datos son equivalentes.
- Guardar semilla aleatoria, versiones y parámetros forma parte del experimento.

### Errores comunes

- Comparar algoritmos sobre datos diferentes.
- No fijar la semilla al generar ruido.
- Mezclar grados y radianes.
- Optimizar un pose graph sin resolver la libertad de gauge.
- Evaluar únicamente el coste sin comparar contra ground truth.

### Mini resumen

La progresión recomendada es: **representar → validar → buscar → optimizar → modelar incertidumbre → robustecer → comparar → integrar**. Si cada etapa produce resultados verificables, el Proyecto Final deja de ser un salto grande y se convierte en la unión natural de prácticas ya comprendidas.

### Conexiones con otros apartados

- [3. Algoritmos fundamentales](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos) para recorridos, caminos y conectividad.
- [5. Matemáticas para optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#5-matematicas-para-optimizacion-en-grafos) para residuos, incertidumbre y mínimos cuadrados.
- [6. Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-graph-slam-y-slam-basado-en-grafos) para el problema completo de estimación.

### Posibles relaciones con otras disciplinas

La implementación puede apoyarse en Python y testing de la wiki de [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki). Una extensión con datos simulados puede conectarse con [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki), y una integración robótica completa puede usar [ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki).

### Siguiente lectura recomendada

Continúa con [8. Proyecto Final — Graph SLAM 2D robusto](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#8-proyecto-final-graph-slam-2d-robusto).

---

### Mini resumen del apartado 7

Las librerías automatizan parte de la resolución, pero no sustituyen el modelo. Una práctica reproducible debe definir datos, variables, factores, ruido, gauge, métricas y condiciones de comparación antes de elegir el optimizador.

---

<a id="8-proyecto-final-graph-slam-2d-robusto"></a>

# 8. Proyecto Final — Graph SLAM 2D robusto

## Bibliografía y enlaces de interés

- [Grisetti, Kümmerle, Stachniss y Burgard — *A Tutorial on Graph-Based SLAM*](https://doi.org/10.1109/MITS.2010.939925) — Referencia clásica para formular SLAM como un grafo y resolverlo mediante mínimos cuadrados.
- [GTSAM — Pose2 SLAM Example](https://borglab.github.io/gtsam/pose2slamexample/) — Ejemplo oficial de Pose SLAM 2D con prior, odometría y cierre de bucle.
- [GTSAM by Example — Pose2 SLAM](https://gtbook.github.io/gtsam-examples/Pose2SLAMExample.html) — Desarrollo reproducible del mismo problema desde Python.
- [g2o — General Graph Optimization](https://github.com/RainerKuemmerle/g2o) — Implementación de referencia para optimización de grafos.
- [SciPy — `least_squares`](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html) — Alternativa sencilla para construir un primer back-end reproducible en Python.

El Proyecto Final integra los conocimientos de la hoja en un problema único: **construir, corromper, optimizar, validar y visualizar un Pose Graph SLAM 2D**. El objetivo no es esconder la matemática detrás de una librería, sino comprobar que cada decisión del sistema puede explicarse mediante los conceptos estudiados.

```mermaid
flowchart LR
    GT["Ground truth"] --> ODO["Odometría con deriva"]
    ODO --> G["Pose graph"]
    LC["Loop closures"] --> G
    P["Prior"] --> G
    G --> R["Residuos + información"]
    R --> OPT["GN / LM / least_squares"]
    ROB["Kernel robusto"] --> OPT
    OPT --> X["Trayectoria optimizada"]
    X --> M["Métricas + visualización"]
    M --> TEST["Tests y conclusiones"]
```

La versión mínima debe funcionar únicamente con poses 2D y odometría; después se incorporan cierres de bucle, incertidumbre y robustez. Las extensiones con landmarks, ROS2 o Gazebo son útiles cuando aporten valor, pero no son necesarias para considerar completo el núcleo matemático del proyecto.

---

<a id="8-1-problema-objetivos-y-criterios-de-exito"></a>

## 8.1. Problema, objetivos y criterios de éxito

El proyecto parte de una trayectoria 2D conocida que actúa como *ground truth*. A partir de ella se generan mediciones relativas con ruido. Al integrar esas mediciones aparece deriva y la trayectoria deja de cerrar correctamente. El pose graph debe recuperar una solución global más coherente.

```mermaid
flowchart LR
    A["Trayectoria real"] --> B["Mediciones relativas"]
    B --> C["Trayectoria con deriva"]
    C --> D["Grafo de restricciones"]
    D --> E["Optimización"]
    E --> F["Trayectoria corregida"]
```

**Criterios mínimos de éxito:**

1. la trayectoria odométrica debe mostrar deriva medible;
2. el grafo debe permanecer conectado;
3. debe existir un prior que elimine la libertad de gauge;
4. al menos un cierre de bucle correcto debe reducir el error global;
5. la optimización debe disminuir el coste;
6. el error final respecto al ground truth debe mejorar frente a la odometría;
7. un outlier controlado debe degradar la solución no robusta;
8. una pérdida robusta debe reducir la influencia de ese outlier;
9. el experimento debe poder repetirse con la misma semilla y parámetros.

### Mini resumen

El proyecto no se considera terminado porque “se vea bien”. Debe demostrar cuantitativamente que el modelo y el optimizador mejoran una estimación degradada de forma controlada.

---

<a id="8-2-conceptos-integrados-y-arquitectura"></a>

## 8.2. Conceptos integrados y arquitectura

El proyecto reutiliza conceptos de casi toda la hoja, pero solo donde tienen una función real.

```mermaid
flowchart LR
    F["Fundamentos"] --> P["Proyecto"]
    REP["Representación"] --> P
    ALG["Conectividad y búsqueda"] --> P
    OPT["Optimización"] --> P
    SLAM["Graph SLAM"] --> P
    TOOLS["Herramientas"] --> P
```

| Bloque | Uso dentro del proyecto |
|---|---|
| Fundamentos de grafos | poses como vértices y mediciones como aristas |
| Representación computacional | listas de factores, índices, matrices dispersas |
| BFS/DFS o Union-Find | validación de conectividad del grafo |
| Caminos mínimos | extensión opcional: planificar sobre el mapa corregido |
| Grafos de restricciones | formulación matemática del pose graph |
| Covarianza e información | ponderación de cada medición |
| Priors | fijación del gauge |
| Jacobianos | linealización de residuos |
| Gauss-Newton / LM | optimización no lineal |
| Loop closure | corrección de deriva global |
| Asociación de datos | aceptación o rechazo de cierres |
| Funciones robustas | reducción de influencia de outliers |
| Librerías | validación frente a SciPy/GTSAM/g2o |

La geometría de poses y transformaciones debe enlazarse con [Matrices de Transformación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Matrices-de-Transformación) en lugar de repetir allí toda la teoría de frames, composición e inversión.

---

<a id="8-3-generacion-de-datos-y-star-ground-truth-star"></a>

## 8.3. Generación de datos y *ground truth*

La primera versión debe usar datos sintéticos para conocer exactamente el error introducido. Esto permite separar errores del algoritmo de errores debidos a sensores reales.

```mermaid
flowchart LR
    T["Trayectoria 2D"] --> Z["Movimientos relativos ideales"]
    Z --> N["Ruido reproducible"]
    N --> O["Odometría"]
    T --> GT["Ground truth"]
    O --> E["Evaluación"]
    GT --> E
```

Recomendaciones:

- utilizar una trayectoria cerrada con cambios de orientación;
- fijar una semilla aleatoria;
- separar ruido traslacional y angular;
- expresar ángulos en radianes;
- conservar tanto mediciones ideales como ruidosas;
- exportar la configuración del experimento.

> **TODO:** durante la revisión específica del Proyecto Final, convertir esta fase en un script principal reutilizando las funciones ya desarrolladas en los apartados 5 y 6.

---

<a id="8-4-construccion-del-pose-graph"></a>

## 8.4. Construcción del pose graph

Cada pose se modela como una variable \(x_i=[x_i,y_i,\theta_i]\). Las mediciones de odometría conectan poses consecutivas y un prior fija la primera pose.

```mermaid
flowchart LR
    P0["x0"] -->|"z01"| P1["x1"]
    P1 -->|"z12"| P2["x2"]
    P2 -->|"z23"| P3["x3"]
    PR["prior"] --> P0
    P3 -. "loop closure" .-> P0
```

Antes de optimizar deben comprobarse:

- identificadores de nodos únicos;
- conectividad del grafo;
- coherencia de dimensiones;
- matrices de información simétricas y definidas positivas cuando corresponda;
- ausencia de factores que referencien variables inexistentes;
- existencia de una estrategia explícita para el gauge.

La conectividad puede validarse con BFS/DFS o Union-Find. Esta es una integración natural de los algoritmos fundamentales dentro de un proyecto de estimación.

---

<a id="8-5-residuos-incertidumbre-y-optimizacion"></a>

## 8.5. Residuos, incertidumbre y optimización

El back-end debe construir un vector de residuos a partir de la diferencia entre la medición y la relación predicha por las poses actuales. Cada bloque se pondera con su matriz de información.

```mermaid
flowchart LR
    X["Estado actual"] --> H["Predicción"]
    Z["Medición"] --> R["Residuo"]
    H --> R
    OMEGA["Información"] --> W["Residuo ponderado"]
    R --> W
    W --> J["Jacobiano"]
    J --> SYS["Sistema lineal"]
    SYS --> DX["Incremento"]
    DX --> X2["Nuevo estado"]
```

La implementación mínima puede utilizar `scipy.optimize.least_squares`. Una versión docente más profunda puede ensamblar explícitamente \(H=J^T WJ\) y \(b=J^TWr\), aplicar damping y resolver el incremento. El resultado debe compararse con una librería de grafos cuando sea posible.

**Métricas de convergencia recomendadas:** coste inicial/final, norma del incremento, número de iteraciones y condición/rango del sistema cuando sea útil para diagnosticar gauge o degeneración.

---

<a id="8-6-loop-closure-outliers-y-robustez"></a>

## 8.6. Loop closure, outliers y robustez

El proyecto debe incluir dos experimentos diferentes: un cierre de bucle correcto y un cierre de bucle falso introducido de forma deliberada. De esta forma se observa por separado el beneficio del loop closure y el riesgo de una asociación incorrecta.

```mermaid
flowchart LR
    LC1["Loop correcto"] --> O1["Optimización"]
    LC2["Loop falso"] --> O2["Mínimos cuadrados"]
    LC2 --> R["Huber / Cauchy"]
    R --> O3["Optimización robusta"]
    O2 --> C["Comparación"]
    O3 --> C
```

No debe afirmarse que una función robusta “arregla” una asociación falsa. Su función es reducir la influencia de residuos incompatibles; la identidad de las correspondencias sigue siendo responsabilidad del front-end o del sistema de verificación geométrica.

---

<a id="8-7-tests-metricas-y-validacion"></a>

## 8.7. Tests, métricas y validación

El Proyecto Final debe tratar la validación como parte del algoritmo, no como una fase opcional al final.

```mermaid
flowchart LR
    U["Tests unitarios"] --> V["Validación de factores"]
    V --> M["Métricas"]
    M --> R["Regresión"]
    R --> REP["Informe reproducible"]
```

**Tests mínimos sugeridos:**

- composición e inversión de poses;
- normalización angular;
- residuo cero para una medición ideal;
- consistencia de Jacobiano numérico/analítico cuando se implemente;
- simetría de la Hessiana;
- conectividad del grafo;
- disminución de coste en un caso pequeño conocido;
- reproducibilidad con semilla fija.

**Métricas:** RMSE de posición, RMSE angular, error de cierre, coste total, coste por tipo de factor y pesos robustos finales.

Para la organización del código y los tests puede utilizarse la wiki de [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki), evitando duplicar aquí una explicación general de Python o testing.

---

<a id="8-8-visualizacion-y-resultados"></a>

## 8.8. Visualización y resultados

La visualización debe permitir diagnosticar, no únicamente decorar. Como mínimo deben aparecer ground truth, odometría y solución optimizada en el mismo sistema de referencia.

```mermaid
flowchart LR
    GT["Ground truth"] --> FIG["Figura comparativa"]
    ODO["Odometría"] --> FIG
    OPT["Optimizada"] --> FIG
    LC["Loop closures"] --> FIG
    FIG --> TAB["Tabla de métricas"]
```

Puede reutilizarse como referencia visual el material ya desarrollado en esta hoja:

![Pose Graph SLAM 2D](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/02_pose_graph_slam_basico.png)

> Esta imagen sirve como referencia del tipo de resultado que debe producir el proyecto. La versión final del Proyecto debe incorporar una figura propia que compare los experimentos definidos en este apartado.

> **TODO:** generar la figura final específica del Proyecto Final cuando se consolide el script principal.

> **TODO:** añadir un vídeo o GIF del experimento completo únicamente si aporta información adicional sobre la evolución de la optimización.

---

<a id="8-9-extensiones-con-landmarks-ros2-y-gazebo"></a>

## 8.9. Extensiones con landmarks, ROS2 y Gazebo

El núcleo del proyecto debe poder ejecutarse sin middleware ni simulador. Una vez validado, puede ampliarse con datos más realistas.

```mermaid
flowchart LR
    CORE["Pose Graph 2D validado"] --> L["Landmarks"]
    CORE --> ROS["ROS2"]
    CORE --> GZ["Gazebo"]
    ROS --> BAG["rosbag / topics"]
    GZ --> SENS["Odometría / LiDAR / IMU"]
    SENS --> BAG
    BAG --> CORE
```

- **Landmarks:** reutiliza los apartados 6.4 y 6.5 para añadir observaciones pose-landmark.
- **ROS2:** puede emplearse para transportar odometría, sensores y resultados del optimizador. La explicación general de nodos, topics y launch pertenece a la [wiki de ROS2](https://github.com/IvanCS-Chenfu/ROS2/wiki).
- **Gazebo:** puede generar una trayectoria y sensores simulados. La configuración del simulador pertenece a la [wiki de Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki).

Estas extensiones deben añadirse solo después de que el back-end sea correcto sobre datos sintéticos controlados.

---

<a id="8-10-entregables-y-criterio-de-finalizacion"></a>

## 8.10. Entregables y criterio de finalización

Un Proyecto Final completo debería producir: código reproducible, configuración del experimento, tests, figuras, tabla de métricas y una explicación de las decisiones matemáticas.

```mermaid
flowchart LR
    C["Código"] --> R["Reproducibilidad"]
    T["Tests"] --> R
    F["Figuras"] --> I["Informe"]
    M["Métricas"] --> I
    R --> I
    I --> END["Proyecto validado"]
```

Checklist de cierre:

- [ ] el script se ejecuta desde un entorno limpio documentado;
- [ ] la semilla y parámetros están registrados;
- [ ] existe un caso base con odometría;
- [ ] existe un caso con loop closure correcto;
- [ ] existe un caso con outlier;
- [ ] existe una comparación robusta/no robusta;
- [ ] los tests principales pasan;
- [ ] se muestran métricas antes y después;
- [ ] las figuras permiten inspeccionar el grafo y la trayectoria;
- [ ] se explican limitaciones y extensiones;
- [ ] los conceptos externos enlazan a su wiki canónica en lugar de duplicarse.

### Mini resumen del apartado 8

El Proyecto Final demuestra la cadena completa **modelo → datos → restricciones → incertidumbre → optimización → robustez → validación → resultados**. Su valor está en integrar los conceptos anteriores en un experimento reproducible y medible, no en utilizar el mayor número posible de herramientas.

---

## 🔝 Volver a los índices

- [Volver al índice de esta página](#indice-grafos-7)
- [Volver al índice maestro de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)

## 🏁 Fin de la hoja

Esta es la última página física de **Grafos**.

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
