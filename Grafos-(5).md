<a id="grafos-5"></a>

# Grafos (5)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **6.5** y reúne el resto del temario hasta el apartado **8.4**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

---

<a id="indice-grafos-5"></a>

## 📑 Índice de esta quinta página

6. **Continuación de Graph SLAM y SLAM basado en grafos**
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

<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

Una observación pose-landmark relaciona:

```text
la pose del robot

con

una referencia del entorno
```

La medición indica cómo percibe el sensor al landmark desde la pose actual.

La predicción indica cómo debería percibirse ese mismo landmark según las estimaciones actuales de pose y mapa.

El error de observación compara ambas cantidades:

```math
e_{ij}
=
\hat z_{ij}
-
z_{ij}
```

donde:

- $x_i$ es la pose del robot;
- $l_j$ es el landmark;
- $z_{ij}$ es la observación medida;
- $\hat z_{ij}=h(x_i,l_j)$ es la observación predicha;
- $e_{ij}$ es el residuo pose-landmark.

```text
medición:
lo que observó el sensor

predicción:
lo que debería observar
según el estado actual

residuo:
diferencia entre ambas
```

En un sensor de rango y rumbo:

```math
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
```

La predicción se calcula a partir de la geometría entre la pose y el landmark:

```math
\hat r_{ij}
=
\sqrt{
(l_{x_j}-p_{x_i})^2
+
(l_{y_j}-p_{y_i})^2
}
```

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left[
\operatorname{atan2}
\left(
l_{y_j}-p_{y_i},
l_{x_j}-p_{x_i}
\right)
-
\theta_i
\right]
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
\hat r_{ij}-r_{ij}\\
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
\end{bmatrix}
```

La normalización angular es imprescindible.

Dos ángulos próximos a $-\pi$ y $\pi$ pueden representar direcciones casi idénticas, aunque una resta directa produzca un error cercano a $2\pi$.

```mermaid
flowchart LR
    X["Pose estimada xi"]
    L["Landmark estimado lj"]
    H["Modelo h(xi, lj)"]
    P["Predicción ẑij"]
    Z["Medición zij"]
    E["Residuo eij"]
    C["Coste"]
    O["Optimización"]

    X --> H
    L --> H
    H --> P
    P --> E
    Z --> E
    E --> C
    C --> O
    O --> X
    O --> L

    click X "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click L "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados"
```

La idea central es:

```text
la geometría genera una predicción

el sensor genera una medición

la diferencia produce un residuo

la incertidumbre pondera ese residuo

la optimización modifica pose y landmark
para reducirlo
```

---

### 6.5.1. Idea central

Una observación pose-landmark no compara directamente dos posiciones globales.

Compara:

```text
una medición expresada
en el sistema del sensor

con

una predicción expresada
en ese mismo sistema
```

La condición más importante es:

```math
\text{medición y predicción}
```

deben representar la misma magnitud, con:

- la misma dimensión;
- las mismas unidades;
- el mismo orden de componentes;
- el mismo sistema de referencia;
- la misma convención angular.

---

### 6.5.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir una observación pose-landmark;
2. distinguir medición y predicción;
3. definir el residuo;
4. explicar una función de observación;
5. representar una pose 2D;
6. representar un landmark 2D;
7. calcular la diferencia global pose-landmark;
8. transformar esa diferencia al marco local;
9. calcular una predicción cartesiana;
10. calcular una predicción de rango;
11. calcular una predicción de rumbo;
12. calcular una predicción rango-rumbo;
13. normalizar errores angulares;
14. distinguir error geométrico y error ponderado;
15. interpretar una covarianza de observación;
16. interpretar una matriz de información;
17. calcular un error de Mahalanobis;
18. construir un coste de mínimos cuadrados;
19. separar error de distancia y error angular;
20. interpretar el signo del residuo;
21. mantener una convención consistente;
22. comprender el papel de la calibración;
23. reconocer errores extrínsecos;
24. reconocer errores intrínsecos;
25. comprender el marco del robot;
26. comprender el marco del sensor;
27. introducir una transformación sensor-robot;
28. interpretar el jacobiano respecto a la pose;
29. interpretar el jacobiano respecto al landmark;
30. comprender la linealización;
31. interpretar la sensibilidad angular;
32. interpretar la sensibilidad a la distancia;
33. reconocer observaciones degeneradas;
34. comprender el efecto del ruido;
35. reconocer outliers;
36. aplicar una función robusta;
37. comprender el rechazo de asociaciones incorrectas;
38. relacionar el residuo con la optimización;
39. distinguir landmark conocido y desconocido;
40. relacionar el error con calibración;
41. relacionar el error con visión;
42. relacionar el error con error de reproyección;
43. conectar el problema con bundle adjustment;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura geométrica;
47. planificar una animación opcional;
48. conectar el apartado con SLAM de landmarks;
49. conectar el apartado con incertidumbre;
50. preparar el siguiente bloque de optimización.

---

### 6.5.3. Variables del problema

En 2D, la pose del robot es:

```math
x_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
```

El landmark puntual es:

```math
l_j
=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}
\end{bmatrix}
```

La observación depende de ambas variables:

```math
z_{ij}
=
h(x_i,l_j)
+
n_{ij}
```

donde:

```math
n_{ij}
```

representa el ruido de medición.

---

### 6.5.4. Medición

La medición es el valor proporcionado por el sensor.

Ejemplos:

```text
rango:
3.42 m

rumbo:
18.7°

posición local:
(3.24 m, 1.06 m)

píxel:
(428 px, 217 px)
```

La medición no se calcula a partir de la estimación actual.

Procede de datos sensoriales.

---

### 6.5.5. Predicción

La predicción se calcula a partir del estado estimado.

```math
\hat z_{ij}
=
h(x_i,l_j)
```

Si cambia la pose:

```math
x_i
```

cambia la predicción.

Si el landmark es variable y cambia:

```math
l_j
```

también cambia la predicción.

---

### 6.5.6. Residuo

En este apartado se utilizará la convención:

```math
e_{ij}
=
\hat z_{ij}
-
z_{ij}
```

También es posible encontrar:

```math
e_{ij}
=
z_{ij}
-
\hat z_{ij}
```

Ambas convenciones son válidas si se mantienen de forma coherente en:

- residuos;
- jacobianos;
- gradiente;
- pruebas;
- documentación.

Cambiar únicamente el signo del residuo sin actualizar el resto produce errores.

---

### 6.5.7. Diferencia global entre pose y landmark

La diferencia en el marco global es:

```math
d_{ij}
=
l_j-p_i
```

con:

```math
p_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
```

Por componentes:

```math
\Delta x_{ij}
=
l_{x_j}-p_{x_i}
```

```math
\Delta y_{ij}
=
l_{y_j}-p_{y_i}
```

---

### 6.5.8. Distancia predicha

La distancia geométrica es:

```math
\hat r_{ij}
=
\left\|
d_{ij}
\right\|_2
```

Por tanto:

```math
\hat r_{ij}
=
\sqrt{
\Delta x_{ij}^2
+
\Delta y_{ij}^2
}
```

La distancia no depende directamente de la orientación del robot.

---

### 6.5.9. Dirección global hacia el landmark

La dirección global es:

```math
\alpha_{ij}
=
\operatorname{atan2}
\left(
\Delta y_{ij},
\Delta x_{ij}
\right)
```

Este ángulo se mide respecto al eje global.

Todavía no es el rumbo observado por el robot.

---

### 6.5.10. Rumbo predicho

El rumbo relativo se obtiene restando la orientación del robot:

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left(
\alpha_{ij}-\theta_i
\right)
```

Por tanto:

```math
\hat\beta_{ij}
=
\operatorname{wrap}
\left[
\operatorname{atan2}
\left(
\Delta y_{ij},
\Delta x_{ij}
\right)
-
\theta_i
\right]
```

---

### 6.5.11. Observación rango-rumbo

La predicción completa es:

```math
\hat z_{ij}
=
\begin{bmatrix}
\hat r_{ij}\\
\hat\beta_{ij}
\end{bmatrix}
```

La medición es:

```math
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
```

con:

```math
e_r
=
\hat r_{ij}-r_{ij}
```

```math
e_\beta
=
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
```

---

### 6.5.12. Interpretación del error de distancia

Si:

```math
e_r>0
```

la distancia predicha es mayor que la medida.

```text
predicción:
landmark más lejos

medición:
landmark más cerca
```

Si:

```math
e_r<0
```

la predicción sitúa el landmark demasiado cerca.

---

### 6.5.13. Interpretación del error angular

Si:

```math
e_\beta>0
```

la dirección predicha queda girada en sentido positivo respecto a la medición.

Si:

```math
e_\beta<0
```

queda girada en sentido negativo.

La interpretación exacta depende de la convención de signos del sistema de coordenadas.

---

### 6.5.14. Normalización angular

La función:

```math
\operatorname{wrap}(\phi)
```

transforma el ángulo al intervalo:

```math
[-\pi,\pi)
```

Una forma habitual es:

```math
\operatorname{wrap}(\phi)
=
(\phi+\pi)
\bmod
2\pi
-
\pi
```

Ejemplo:

```math
\hat\beta=179^\circ
```

```math
\beta=-179^\circ
```

La resta directa produce:

```math
358^\circ
```

pero el error correcto es:

```math
-2^\circ
```

---

### 6.5.15. Ejemplo geométrico sencillo

Supongamos:

```math
x_i
=
\begin{bmatrix}
1\\
2\\
30^\circ
\end{bmatrix}
```

y:

```math
l_j
=
\begin{bmatrix}
5\\
5
\end{bmatrix}
```

La diferencia global es:

```math
d_{ij}
=
\begin{bmatrix}
4\\
3
\end{bmatrix}
```

La distancia predicha es:

```math
\hat r_{ij}
=
\sqrt{4^2+3^2}
=
5\ \text{m}
```

La dirección global es:

```math
\alpha_{ij}
=
\operatorname{atan2}(3,4)
\approx
36.87^\circ
```

El rumbo predicho es:

```math
\hat\beta_{ij}
=
36.87^\circ-30^\circ
=
6.87^\circ
```

---

### 6.5.16. Ejemplo de residuo rango-rumbo

Supongamos que el sensor mide:

```math
z_{ij}
=
\begin{bmatrix}
4.80\ \text{m}\\
8.50^\circ
\end{bmatrix}
```

La predicción anterior era:

```math
\hat z_{ij}
=
\begin{bmatrix}
5.00\ \text{m}\\
6.87^\circ
\end{bmatrix}
```

Entonces:

```math
e_r
=
5.00-4.80
=
0.20\ \text{m}
```

```math
e_\beta
=
6.87^\circ-8.50^\circ
=
-1.63^\circ
```

El residuo es:

```math
e_{ij}
=
\begin{bmatrix}
0.20\ \text{m}\\
-1.63^\circ
\end{bmatrix}
```

---

### 6.5.17. Unidades diferentes

El vector anterior mezcla:

```text
metros

radianes
```

No debe calcularse una norma euclídea directa sin ponderación.

No tendría sentido comparar:

```math
0.20\ \text{m}
```

con:

```math
0.0284\ \text{rad}
```

como si fueran la misma magnitud.

La covarianza resuelve este problema.

---

### 6.5.18. Covarianza de la observación

Para rango-rumbo:

```math
\Sigma_{ij}
=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
```

donde:

- $\sigma_r$ es la desviación típica del rango;
- $\sigma_\beta$ es la desviación típica angular.

La covarianza expresa la incertidumbre del sensor.

---

### 6.5.19. Matriz de información

La matriz de información es:

```math
\Omega_{ij}
=
\Sigma_{ij}^{-1}
```

Si la covarianza es diagonal:

```math
\Omega_{ij}
=
\begin{bmatrix}
1/\sigma_r^2&0\\
0&1/\sigma_\beta^2
\end{bmatrix}
```

Una componente precisa recibe mayor peso.

Una componente incierta recibe menor peso.

---

### 6.5.20. Error de Mahalanobis

El error ponderado es:

```math
s_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
```

Con covarianza diagonal:

```math
s_{ij}
=
\frac{e_r^2}{\sigma_r^2}
+
\frac{e_\beta^2}{\sigma_\beta^2}
```

Esta expresión compara cada componente con su propia escala de incertidumbre.

---

### 6.5.21. Coste de la observación

La contribución cuadrática puede definirse como:

```math
F_{ij}
=
\frac{1}{2}
e_{ij}^T
\Omega_{ij}
e_{ij}
```

El coste total incluye todas las observaciones:

```math
F_{\mathrm{landmarks}}
=
\sum_{(i,j)\in E_{\mathrm{obs}}}
F_{ij}
```

---

### 6.5.22. Observación cartesiana local

Un sensor también puede proporcionar:

```math
z_{ij}^{\mathrm{cart}}
=
\begin{bmatrix}
z_x\\
z_y
\end{bmatrix}
```

La predicción es:

```math
\hat z_{ij}^{\mathrm{cart}}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
```

El residuo es:

```math
e_{ij}^{\mathrm{cart}}
=
\hat z_{ij}^{\mathrm{cart}}
-
z_{ij}^{\mathrm{cart}}
```

---

### 6.5.23. Rotación del marco global al local

La matriz global del robot es:

```math
R(\theta_i)
=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
```

Para transformar un vector global al marco del robot se utiliza:

```math
R(\theta_i)^T
```

Por tanto:

```math
\begin{bmatrix}
\hat z_x\\
\hat z_y
\end{bmatrix}
=
R(\theta_i)^T
\begin{bmatrix}
\Delta x\\
\Delta y
\end{bmatrix}
```

---

### 6.5.24. Conversión entre cartesiano y rango-rumbo

Desde coordenadas locales:

```math
z_x
```

y:

```math
z_y
```

se obtiene:

```math
r
=
\sqrt{z_x^2+z_y^2}
```

```math
\beta
=
\operatorname{atan2}(z_y,z_x)
```

En sentido inverso:

```math
z_x
=
r\cos\beta
```

```math
z_y
=
r\sin\beta
```

---

### 6.5.25. Comparación de modelos de observación

| Modelo | Medición | Dimensión | Ventaja principal |
|---|---|---:|---|
| Rango | \(r\) | 1 | Modelo sencillo |
| Rumbo | \(\beta\) | 1 | Dirección sin distancia |
| Rango-rumbo | \((r,\beta)\) | 2 | Interpretación geométrica directa |
| Cartesiano local | \((z_x,z_y)\) | 2 | Residuo euclídeo local |
| Píxel | \((u,v)\) | 2 | Modelo natural de cámara |
| Pose relativa | \(SE(2)\) o \(SE(3)\) | 3 o 6 | Landmarks orientados |

El modelo debe corresponder al sensor real.

---

### 6.5.26. Marco del robot y marco del sensor

El sensor puede no coincidir con el origen del robot.

Se necesita una transformación extrínseca:

```math
T_{RS}
```

donde:

- $R$ representa el marco del robot;
- $S$ representa el marco del sensor.

La predicción correcta debe incluir esa transformación.

---

### 6.5.27. Extrínseca del sensor

Si la pose global del robot es:

```math
T_{WR}
```

y la transformación robot-sensor es:

```math
T_{RS}
```

la pose global del sensor es:

```math
T_{WS}
=
T_{WR}T_{RS}
```

El landmark debe transformarse al marco del sensor mediante:

```math
p_S
=
T_{SW}p_W
```

Ignorar la extrínseca introduce un error sistemático.

---

### 6.5.28. Error de calibración

Una calibración extrínseca incorrecta puede producir:

- sesgo en distancia;
- sesgo angular;
- errores dependientes de la orientación;
- residuos coherentes en muchas observaciones;
- deformación del mapa.

La optimización puede intentar compensar el error moviendo poses y landmarks, aunque el problema real esté en la calibración.

---

### 6.5.29. Calibración como variable

En algunos problemas, los parámetros de calibración también pueden optimizarse.

El estado puede ampliarse:

```math
Y
=
\begin{bmatrix}
X\\
L\\
C
\end{bmatrix}
```

donde:

```math
C
```

contiene parámetros intrínsecos o extrínsecos.

La observación pasa a ser:

```math
\hat z_{ij}
=
h(x_i,l_j,C)
```

---

### 6.5.30. Jacobiano de la observación

La linealización es:

```math
e_{ij}
\left(
x_i\oplus\Delta x_i,
l_j+\Delta l_j
\right)
\approx
e_{ij}
+
A_{ij}\Delta x_i
+
B_{ij}\Delta l_j
```

donde:

```math
A_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta x_i}
```

```math
B_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta l_j}
```

---

### 6.5.31. Jacobiano del rango

Sea:

```math
q
=
\Delta x^2+\Delta y^2
```

y:

```math
\hat r
=
\sqrt q
```

Las derivadas respecto al landmark son:

```math
\frac{\partial\hat r}
{\partial l_x}
=
\frac{\Delta x}{\hat r}
```

```math
\frac{\partial\hat r}
{\partial l_y}
=
\frac{\Delta y}{\hat r}
```

Respecto a la posición de la pose cambian de signo.

---

### 6.5.32. Jacobiano del rumbo

La dirección global es:

```math
\alpha
=
\operatorname{atan2}(\Delta y,\Delta x)
```

Sus derivadas son:

```math
\frac{\partial\alpha}
{\partial\Delta x}
=
-\frac{\Delta y}{q}
```

```math
\frac{\partial\alpha}
{\partial\Delta y}
=
\frac{\Delta x}{q}
```

Como:

```math
\hat\beta
=
\alpha-\theta
```

se cumple:

```math
\frac{\partial\hat\beta}
{\partial\theta}
=
-1
```

---

### 6.5.33. Jacobiano completo rango-rumbo

Con el orden:

```math
x_i=
\begin{bmatrix}
p_x&p_y&\theta
\end{bmatrix}^T
```

el jacobiano de la predicción respecto a la pose es:

```math
\frac{\partial h}{\partial x_i}
=
\begin{bmatrix}
-\Delta x/\hat r&
-\Delta y/\hat r&
0
\\
\Delta y/q&
-\Delta x/q&
-1
\end{bmatrix}
```

Respecto al landmark:

```math
\frac{\partial h}{\partial l_j}
=
\begin{bmatrix}
\Delta x/\hat r&
\Delta y/\hat r
\\
-\Delta y/q&
\Delta x/q
\end{bmatrix}
```

El signo final depende de la convención utilizada para el residuo.

---

### 6.5.34. Sensibilidad cerca del robot

Cuando:

```math
\hat r\rightarrow0
```

aparecen divisiones por:

```math
\hat r
```

y:

```math
q
```

El rumbo deja de estar bien definido si el landmark coincide con la pose.

Por ello suele imponerse un alcance mínimo.

---

### 6.5.35. Sensibilidad angular a larga distancia

Un pequeño error angular puede desplazar mucho la predicción cartesiana de un landmark lejano.

Aproximadamente:

```math
\Delta s
\approx
r\Delta\theta
```

Con:

```math
r=10\ \text{m}
```

y:

```math
\Delta\theta=1^\circ
\approx0.01745\ \text{rad}
```

el desplazamiento lateral aproximado es:

```math
0.1745\ \text{m}
```

---

### 6.5.36. Landmark conocido

Si el landmark es conocido:

```math
l_j
=
l_j^{\mathrm{fijo}}
```

el factor solo optimiza la pose.

El jacobiano global contiene un bloque asociado a:

```math
x_i
```

pero no columnas para:

```math
l_j
```

La observación aporta información absoluta sobre la pose.

---

### 6.5.37. Landmark desconocido

Si el landmark es una variable, el factor modifica:

```text
la pose

y

la posición del landmark
```

El mismo residuo puede reducirse:

- moviendo la pose;
- moviendo el landmark;
- moviendo ambos;
- ajustando otras variables conectadas.

La solución depende de todas las restricciones del grafo.

---

### 6.5.38. Varias observaciones del mismo landmark

Supongamos:

```text
x1 ─ l0

x2 ─ l0

x3 ─ l0
```

El landmark debe explicar simultáneamente tres observaciones.

La solución no se ajusta a una única medición.

Busca un equilibrio según:

- geometría;
- incertidumbre;
- odometría;
- priors;
- robustez.

---

### 6.5.39. Asociación de datos incorrecta

Si una observación se conecta al landmark equivocado:

```math
z_{ij}
\rightarrow
l_k
```

con:

```math
k\neq j
```

el residuo puede ser muy grande.

Una asociación falsa puede mover:

- una pose;
- un landmark;
- varias poses conectadas;
- gran parte del mapa.

---

### 6.5.40. Funciones robustas

Una pérdida robusta sustituye el coste cuadrático:

```math
\frac{1}{2}s
```

por:

```math
\rho(s)
```

donde:

```math
s
=
e^T\Omega e
```

El objetivo es reducir la influencia de residuos extremos sin ignorar las observaciones coherentes.

---

### 6.5.41. Kernel de Huber

Para un umbral:

```math
\delta
```

el coste de Huber puede escribirse como:

```math
\rho(s)
=
\begin{cases}
\frac{1}{2}s,
&
\sqrt{s}\le\delta
\\
\delta\sqrt{s}
-
\frac{1}{2}\delta^2,
&
\sqrt{s}>\delta
\end{cases}
```

Los residuos pequeños conservan comportamiento cuadrático.

Los grandes crecen de forma aproximadamente lineal.

---

### 6.5.42. Error de reproyección visual

En una cámara, el landmark 3D se proyecta a píxel:

```math
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
```

La medición es:

```math
z_{ij}
=
\begin{bmatrix}
u_{ij}\\
v_{ij}
\end{bmatrix}
```

El residuo es:

```math
e_{ij}^{\mathrm{repr}}
=
\hat z_{ij}
-
z_{ij}
```

La idea es la misma:

```text
predicción geométrica

menos

medición sensorial
```

---

### 6.5.43. Relación con bundle adjustment

En *bundle adjustment* se optimizan:

```text
poses de cámara

puntos 3D

a veces calibración
```

El coste principal es la suma de errores de reproyección:

```math
F
=
\sum_{i,j}
e_{ij}^{T}
\Omega_{ij}
e_{ij}
```

Por tanto, el error pose-landmark es una pieza fundamental del SLAM visual.

---

### 6.5.44. Errores comunes

#### Restar ángulos sin normalizar

Puede aparecer un residuo cercano a \(2\pi\) cuando el error real es pequeño.

#### Mezclar grados y radianes

Las funciones trigonométricas suelen trabajar en radianes.

#### Comparar magnitudes en marcos diferentes

La medición y la predicción deben estar en el mismo marco.

#### Ignorar la extrínseca del sensor

El sensor puede estar desplazado y rotado respecto al robot.

#### Invertir el sentido de la transformación

Transformar mundo a sensor no es lo mismo que sensor a mundo.

#### Utilizar una convención de residuo inconsistente

Cambiar el signo exige cambiar los jacobianos.

#### Calcular una norma sin covarianza

Metros y radianes no son directamente comparables.

#### Utilizar una covarianza arbitraria

El peso debe reflejar el sensor.

#### Fijar una incertidumbre angular en grados dentro de una matriz esperada en radianes

El resultado puede quedar escalado incorrectamente.

#### Olvidar la correlación entre componentes

Algunos sensores producen covarianzas no diagonales.

#### No comprobar valores finitos

Una división por rango cero puede generar valores inválidos.

#### No imponer alcance mínimo

El rumbo es inestable cerca de distancia cero.

#### No comprobar campo de visión

Una observación geométricamente imposible no debería aceptarse.

#### Confundir posición global y posición local

El landmark global debe transformarse al marco del sensor.

#### Reutilizar una medición con el landmark equivocado

La asociación de datos forma parte del problema.

#### Optimizar un landmark conocido

Una referencia fija no debe recibir incrementos.

#### Mantener fijo un landmark desconocido

Se impide que el mapa se corrija.

#### No aplicar robustez

Un outlier puede dominar el coste.

#### Utilizar un kernel robusto como sustituto de la asociación

La robustez ayuda, pero no reemplaza la verificación.

#### No validar jacobianos

Un pequeño error de signo puede impedir la convergencia.

#### No separar error geométrico y coste ponderado

Un residuo pequeño puede ser importante si la medición es muy precisa.

#### Ignorar la calibración

Un patrón sistemático de residuos puede proceder del sensor, no del mapa.

#### Comparar solo el coste total

También deben observarse los componentes de distancia y ángulo.

#### No conservar medición, predicción y residuo por separado

La depuración se vuelve mucho más difícil.

---

### 6.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_error_pose_landmark.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/05_error_pose_landmark.py)

El script construye el grafo mínimo:

```text
x0 ───────── l0
   observación
    rango-rumbo
```

El ejemplo contiene:

```text
1 pose

1 landmark

1 factor pose-landmark

1 extrínseca robot-sensor

1 medición rango-rumbo

1 predicción

1 residuo

1 covarianza

1 matriz de información

1 kernel robusto de Huber
```

La pose es:

```math
x_0=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
```

El landmark es:

```math
l_0=
\begin{bmatrix}
l_x\\
l_y
\end{bmatrix}
```

La observación es:

```math
z=
\begin{bmatrix}
r\\
\beta
\end{bmatrix}
```

La predicción se calcula mediante:

```math
\hat z=h(x_0,l_0)
```

y el residuo utiliza:

```math
e=\hat z-z
```

Los parámetros deterministas son:

```python
LANDMARK_REAL = np.array([5.00, 4.20], dtype=float)
LANDMARK_ESTIMADO_INICIAL = np.array([4.72, 4.48], dtype=float)

# Transformación rígida desde el marco del robot al marco del sensor.
EXTRINSECA_SENSOR_REAL = np.array(
    [0.28, 0.06, np.deg2rad(5.0)],
    dtype=float,
)
EXTRINSECA_SENSOR_ERRONEA = np.array(
    [0.36, -0.02, np.deg2rad(8.0)],
    dtype=float,
)

RUIDO_MEDICION = np.array(
    [-0.065, np.deg2rad(1.25)],
    dtype=float,
)
SIGMAS_OBSERVACION = np.array(
    [0.12, np.deg2rad(2.20)],
    dtype=float,
)

DELTA_HUBER = 2.50
EPSILON_JACOBIANO = 1e-7
LAMBDA_INICIAL = 1e-3
MAX_ITERACIONES = 30
TOLERANCIA_INCREMENTO = 1e-11
TOLERANCIA_COSTE = 1e-13


```

No se utilizan números aleatorios.

---

#### Modelo matemático

La pose global del sensor es:

```math
T_{WS}=T_{WR}T_{RS}
```

El landmark se expresa en el marco del sensor:

```math
p_S=R_S^T(l-p_S^W)
```

Si:

```math
p_S=
\begin{bmatrix}
x_S\\
y_S
\end{bmatrix}
```

la predicción es:

```math
\hat r=\sqrt{x_S^2+y_S^2}
```

```math
\hat\beta=\operatorname{atan2}(y_S,x_S)
```

El residuo angular se normaliza al intervalo:

```math
[-\pi,\pi)
```

---

### 6.5.45.1. Validación, transformaciones y marcos

Estas funciones fijan las convenciones geométricas y permiten transformar poses y puntos entre el mundo, el robot y el sensor.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validación de la pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validación del landmark

Valida un landmark puntual 2D.

```python
def validar_landmark(landmark, nombre="landmark"):
    """Valida un landmark puntual 2D."""

    landmark = np.asarray(landmark, dtype=float)
    if landmark.shape != (2,):
        raise ValueError(f"{nombre} debe contener dos componentes.")
    if not np.all(np.isfinite(landmark)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    return landmark.copy()
```

#### Validación de la medición rango-rumbo

Valida una observación (rango, rumbo).

```python
def validar_medicion_rango_rumbo(medicion, nombre="medición"):
    """Valida una observación (rango, rumbo)."""

    medicion = np.asarray(medicion, dtype=float)
    if medicion.shape != (2,):
        raise ValueError(f"{nombre} debe contener rango y rumbo.")
    if not np.all(np.isfinite(medicion)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    if medicion[0] <= 0.0:
        raise ValueError(f"El rango de {nombre} debe ser positivo.")

    resultado = medicion.copy()
    resultado[1] = normalizar_angulo(resultado[1])
    return resultado
```

#### Matriz de rotación 2D

Crea una matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Crea una matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Conversión de pose a matriz de $SE(2)$

Convierte una pose 2D en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en una pose.

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

#### Composición de poses

Calcula pose_a ⊕ pose_b.

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

#### Inversión de una pose

Calcula la transformación inversa de una pose.

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

#### Transformación global a local

Expresa un punto global en el sistema local de una pose.

```python
def transformar_punto_global_a_local(pose_marco, punto_global):
    """Expresa un punto global en el sistema local de una pose."""

    pose_marco = validar_pose(pose_marco, "pose del marco")
    punto_global = validar_landmark(punto_global, "punto global")
    return rotacion_2d(pose_marco[2]).T @ (punto_global - pose_marco[:2])
```

#### Transformación local a global

Expresa un punto local en el sistema global.

```python
def transformar_punto_local_a_global(pose_marco, punto_local):
    """Expresa un punto local en el sistema global."""

    pose_marco = validar_pose(pose_marco, "pose del marco")
    punto_local = validar_landmark(punto_local, "punto local")
    return pose_marco[:2] + rotacion_2d(pose_marco[2]) @ punto_local
```

#### Pose global del sensor

Calcula la pose global del sensor T_WS = T_WR T_RS.

```python
def calcular_pose_sensor(pose_robot, extrinseca_sensor=EXTRINSECA_SENSOR_REAL):
    """Calcula la pose global del sensor T_WS = T_WR T_RS."""

    return componer_poses_se2(
        validar_pose(pose_robot, "pose del robot"),
        validar_pose(extrinseca_sensor, "extrínseca del sensor"),
    )
```

#### Conversión rango-rumbo a cartesiano

Convierte (rango, rumbo) en coordenadas cartesianas locales.

```python
def rango_rumbo_a_cartesiano(medicion):
    """Convierte (rango, rumbo) en coordenadas cartesianas locales."""

    rango, rumbo = validar_medicion_rango_rumbo(medicion)
    return np.array(
        [rango * np.cos(rumbo), rango * np.sin(rumbo)],
        dtype=float,
    )
```

#### Conversión cartesiano a rango-rumbo

Convierte un vector local 2D en (rango, rumbo).

```python
def cartesiano_a_rango_rumbo(vector_local):
    """Convierte un vector local 2D en (rango, rumbo)."""

    vector_local = validar_landmark(vector_local, "vector local")
    rango = float(np.linalg.norm(vector_local))
    if rango <= 1e-12:
        raise ValueError("El rumbo no está definido para rango cero.")
    rumbo = normalizar_angulo(np.arctan2(vector_local[1], vector_local[0]))
    return np.array([rango, rumbo], dtype=float)
```

### 6.5.45.2. Medición, predicción y residuo

Este bloque crea la medición fija y calcula la predicción, el error de rango, el error angular y el residuo cartesiano.

#### Diferencia global sensor-landmark

Calcula la diferencia global entre el sensor y el landmark.

```python
def calcular_delta_global(pose_sensor, landmark):
    """Calcula la diferencia global entre el sensor y el landmark."""

    pose_sensor = validar_pose(pose_sensor, "pose del sensor")
    landmark = validar_landmark(landmark)
    return landmark - pose_sensor[:2]
```

#### Predicción cartesiana

Predice la posición local cartesiana del landmark.

```python
def predecir_observacion_cartesiana(
    pose_robot,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Predice la posición local cartesiana del landmark."""

    pose_sensor = calcular_pose_sensor(pose_robot, extrinseca_sensor)
    return transformar_punto_global_a_local(pose_sensor, landmark)
```

#### Predicción rango-rumbo

Predice rango y rumbo del landmark desde el sensor.

```python
def predecir_observacion_rango_rumbo(
    pose_robot,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Predice rango y rumbo del landmark desde el sensor."""

    local = predecir_observacion_cartesiana(
        pose_robot,
        landmark,
        extrinseca_sensor,
    )
    return cartesiano_a_rango_rumbo(local)
```

#### Creación de la medición

Crea una medición fija desde la geometría real y ruido determinista.

```python
def crear_medicion_rango_rumbo():
    """Crea una medición fija desde la geometría real y ruido determinista."""

    ideal = predecir_observacion_rango_rumbo(
        POSE_REAL,
        LANDMARK_REAL,
        EXTRINSECA_SENSOR_REAL,
    )
    medida = ideal + RUIDO_MEDICION
    medida[1] = normalizar_angulo(medida[1])
    return {
        "ideal": validar_medicion_rango_rumbo(ideal, "medición ideal"),
        "measured": validar_medicion_rango_rumbo(medida, "medición medida"),
        "noise": RUIDO_MEDICION.copy(),
    }
```

#### Residuo rango-rumbo

Calcula e = predicción - medición con rumbo normalizado.

```python
def calcular_residuo_rango_rumbo(medicion, prediccion):
    """Calcula e = predicción - medición con rumbo normalizado."""

    medicion = validar_medicion_rango_rumbo(medicion, "medición")
    prediccion = validar_medicion_rango_rumbo(prediccion, "predicción")
    return np.array(
        [
            prediccion[0] - medicion[0],
            normalizar_angulo(prediccion[1] - medicion[1]),
        ],
        dtype=float,
    )
```

#### Residuo cartesiano

Compara los vectores cartesianos de medida y predicción.

```python
def calcular_residuo_cartesiano(medicion, prediccion):
    """Compara los vectores cartesianos de medida y predicción."""

    medicion_cartesiana = rango_rumbo_a_cartesiano(medicion)
    prediccion_cartesiana = rango_rumbo_a_cartesiano(prediccion)
    return prediccion_cartesiana - medicion_cartesiana
```

#### Evaluación geométrica completa

Calcula geometría, predicción y residuos de una observación.

```python
def evaluar_observacion(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula geometría, predicción y residuos de una observación."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    medicion = validar_medicion_rango_rumbo(medicion)
    pose_sensor = calcular_pose_sensor(pose, extrinseca_sensor)
    delta_global = calcular_delta_global(pose_sensor, landmark)
    prediccion_cartesiana = transformar_punto_global_a_local(
        pose_sensor,
        landmark,
    )
    prediccion = cartesiano_a_rango_rumbo(prediccion_cartesiana)
    residuo = calcular_residuo_rango_rumbo(medicion, prediccion)
    residuo_cartesiano = calcular_residuo_cartesiano(medicion, prediccion)
    extremo_medido_global = transformar_punto_local_a_global(
        pose_sensor,
        rango_rumbo_a_cartesiano(medicion),
    )

    return {
        "pose": pose.copy(),
        "sensor_pose": pose_sensor,
        "landmark": landmark.copy(),
        "measurement": medicion.copy(),
        "prediction": prediccion,
        "delta_global": delta_global,
        "measurement_cartesian": rango_rumbo_a_cartesiano(medicion),
        "prediction_cartesian": prediccion_cartesiana,
        "measurement_endpoint_global": extremo_medido_global,
        "residual": residuo,
        "raw_angular_error": float(prediccion[1] - medicion[1]),
        "range_error": float(residuo[0]),
        "bearing_error": float(residuo[1]),
        "cartesian_residual": residuo_cartesiano,
        "cartesian_residual_norm": float(np.linalg.norm(residuo_cartesiano)),
    }
```

### 6.5.45.3. Incertidumbre, información y robustez

La incertidumbre permite combinar metros y radianes mediante:

```math
\Sigma=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
```

```math
\Omega=\Sigma^{-1}
```

```math
s=e^T\Omega e
```

#### Covarianza de la observación

Crea la covarianza diagonal de rango y rumbo.

```python
def crear_covarianza_observacion(sigmas=SIGMAS_OBSERVACION):
    """Crea la covarianza diagonal de rango y rumbo."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (2,):
        raise ValueError("Se esperan dos desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Matriz de información

Valida e invierte una covarianza definida positiva.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (2, 2):
        raise ValueError("La covarianza debe tener forma 2x2.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Contribuciones de Mahalanobis

Calcula la contribución de rango y rumbo para Ω diagonal.

```python
def calcular_contribuciones_mahalanobis(residuo, informacion):
    """Calcula la contribución de rango y rumbo para Ω diagonal."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (2,) or informacion.shape != (2, 2):
        raise ValueError("Dimensiones incompatibles.")
    if not np.allclose(informacion, np.diag(np.diag(informacion)), atol=1e-12):
        raise ValueError("La descomposición requiere información diagonal.")
    return residuo**2 * np.diag(informacion)
```

#### Error de Mahalanobis

Calcula s = eᵀΩe.

```python
def calcular_error_mahalanobis(residuo, informacion):
    """Calcula s = eᵀΩe."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (2,) or informacion.shape != (2, 2):
        raise ValueError("Dimensiones incompatibles.")
    return float(residuo.T @ informacion @ residuo)
```

#### Coste cuadrático

Calcula F = 1/2 eᵀΩe.

```python
def calcular_coste_cuadratico(residuo, informacion):
    """Calcula F = 1/2 eᵀΩe."""

    return 0.5 * calcular_error_mahalanobis(residuo, informacion)
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber sobre la norma de Mahalanobis.

```python
def calcular_peso_huber(residuo, informacion, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber sobre la norma de Mahalanobis."""

    delta = float(delta)
    if not np.isfinite(delta) or delta <= 0.0:
        raise ValueError("El umbral de Huber debe ser positivo.")
    raiz = np.sqrt(max(calcular_error_mahalanobis(residuo, informacion), 0.0))
    if raiz <= delta or raiz <= 1e-15:
        return 1.0
    return float(delta / raiz)
```

#### Coste robusto de Huber

Calcula la pérdida de Huber para el residuo ponderado.

```python
def calcular_coste_huber(residuo, informacion, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber para el residuo ponderado."""

    delta = float(delta)
    raiz = np.sqrt(max(calcular_error_mahalanobis(residuo, informacion), 0.0))
    if raiz <= delta:
        return 0.5 * raiz**2
    return float(delta * raiz - 0.5 * delta**2)
```

#### Incorporación de incertidumbre y costes

Añade métricas ponderadas a una evaluación geométrica.

```python
def completar_costes(evaluacion, informacion):
    """Añade métricas ponderadas a una evaluación geométrica."""

    resultado = dict(evaluacion)
    residuo = resultado["residual"]
    resultado["information"] = np.asarray(informacion, dtype=float).copy()
    resultado["mahalanobis"] = calcular_error_mahalanobis(
        residuo,
        informacion,
    )
    resultado["quadratic_cost"] = calcular_coste_cuadratico(
        residuo,
        informacion,
    )
    resultado["huber_weight"] = calcular_peso_huber(
        residuo,
        informacion,
    )
    resultado["huber_cost"] = calcular_coste_huber(
        residuo,
        informacion,
    )
    resultado["contributions"] = calcular_contribuciones_mahalanobis(
        residuo,
        informacion,
    )
    return resultado
```

### 6.5.45.4. Jacobianos, linealización y observabilidad

La observación depende de cinco variables cuando se consideran simultáneamente pose y landmark:

```math
J=
\begin{bmatrix}
J_x&J_l
\end{bmatrix}
\in\mathbb{R}^{2\times5}
```

#### Jacobiano analítico respecto a la pose

Calcula ∂h/∂pose para una observación rango-rumbo.

```python
def calcular_jacobiano_pose_analitico(
    pose,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula ∂h/∂pose para una observación rango-rumbo."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    extrinseca_sensor = validar_pose(extrinseca_sensor, "extrínseca")

    theta = pose[2]
    tx, ty, phi = extrinseca_sensor
    c = np.cos(theta)
    s = np.sin(theta)

    sensor_x = pose[0] + c * tx - s * ty
    sensor_y = pose[1] + s * tx + c * ty
    sensor_theta = normalizar_angulo(theta + phi)

    dx = landmark[0] - sensor_x
    dy = landmark[1] - sensor_y
    q = dx**2 + dy**2
    rango = np.sqrt(q)
    if rango <= 1e-12:
        raise ValueError("El jacobiano no está definido para rango cero.")

    dsx_dtheta = -s * tx - c * ty
    dsy_dtheta = c * tx - s * ty
    ddx_dtheta = -dsx_dtheta
    ddy_dtheta = -dsy_dtheta

    dr_dtheta = (dx * ddx_dtheta + dy * ddy_dtheta) / rango
    db_dtheta = (
        -dy * ddx_dtheta + dx * ddy_dtheta
    ) / q - 1.0

    return np.array(
        [
            [-dx / rango, -dy / rango, dr_dtheta],
            [dy / q, -dx / q, db_dtheta],
        ],
        dtype=float,
    )
```

#### Jacobiano analítico respecto al landmark

Calcula ∂h/∂landmark para una observación rango-rumbo.

```python
def calcular_jacobiano_landmark_analitico(
    pose,
    landmark,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Calcula ∂h/∂landmark para una observación rango-rumbo."""

    pose_sensor = calcular_pose_sensor(pose, extrinseca_sensor)
    dx, dy = calcular_delta_global(pose_sensor, landmark)
    q = dx**2 + dy**2
    rango = np.sqrt(q)
    if rango <= 1e-12:
        raise ValueError("El jacobiano no está definido para rango cero.")

    return np.array(
        [
            [dx / rango, dy / rango],
            [-dy / q, dx / q],
        ],
        dtype=float,
    )
```

#### Jacobianos numéricos

Calcula jacobianos del residuo mediante diferencias centrales.

```python
def calcular_jacobianos_numericos(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula jacobianos del residuo mediante diferencias centrales."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    medicion = validar_medicion_rango_rumbo(medicion)
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("El epsilon debe ser positivo.")

    jac_pose = np.zeros((2, 3), dtype=float)
    jac_landmark = np.zeros((2, 2), dtype=float)

    for columna in range(3):
        delta = np.zeros(3, dtype=float)
        delta[columna] = epsilon
        pose_mas = pose + delta
        pose_menos = pose - delta
        pose_mas[2] = normalizar_angulo(pose_mas[2])
        pose_menos[2] = normalizar_angulo(pose_menos[2])
        e_mas = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose_mas,
                landmark,
                extrinseca_sensor,
            ),
        )
        e_menos = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose_menos,
                landmark,
                extrinseca_sensor,
            ),
        )
        diferencia = e_mas - e_menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_pose[:, columna] = diferencia / (2.0 * epsilon)

    for columna in range(2):
        delta = np.zeros(2, dtype=float)
        delta[columna] = epsilon
        e_mas = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose,
                landmark + delta,
                extrinseca_sensor,
            ),
        )
        e_menos = calcular_residuo_rango_rumbo(
            medicion,
            predecir_observacion_rango_rumbo(
                pose,
                landmark - delta,
                extrinseca_sensor,
            ),
        )
        diferencia = e_mas - e_menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_landmark[:, columna] = diferencia / (2.0 * epsilon)

    return {
        "pose": jac_pose,
        "landmark": jac_landmark,
        "joint": np.hstack((jac_pose, jac_landmark)),
    }
```

#### Comparación de jacobianos

Compara jacobianos analíticos y numéricos.

```python
def comparar_jacobianos(
    pose,
    landmark,
    medicion,
    extrinseca_sensor=EXTRINSECA_SENSOR_REAL,
):
    """Compara jacobianos analíticos y numéricos."""

    analitico_pose = calcular_jacobiano_pose_analitico(
        pose,
        landmark,
        extrinseca_sensor,
    )
    analitico_landmark = calcular_jacobiano_landmark_analitico(
        pose,
        landmark,
        extrinseca_sensor,
    )
    numericos = calcular_jacobianos_numericos(
        pose,
        landmark,
        medicion,
        extrinseca_sensor,
    )
    return {
        "analytic_pose": analitico_pose,
        "numeric_pose": numericos["pose"],
        "analytic_landmark": analitico_landmark,
        "numeric_landmark": numericos["landmark"],
        "analytic_joint": np.hstack((analitico_pose, analitico_landmark)),
        "numeric_joint": numericos["joint"],
        "pose_max_error": float(
            np.max(np.abs(analitico_pose - numericos["pose"]))
        ),
        "landmark_max_error": float(
            np.max(np.abs(analitico_landmark - numericos["landmark"]))
        ),
    }
```

#### Observabilidad local

Calcula rango y nulidad para distintos conjuntos de variables.

```python
def analizar_observabilidad_local(jacobiano_conjunto):
    """Calcula rango y nulidad para distintos conjuntos de variables."""

    jacobiano_conjunto = np.asarray(jacobiano_conjunto, dtype=float)
    if jacobiano_conjunto.ndim != 2:
        raise ValueError("El jacobiano debe ser una matriz.")
    rango = int(np.linalg.matrix_rank(jacobiano_conjunto, tol=1e-9))
    return {
        "shape": jacobiano_conjunto.shape,
        "rank": rango,
        "nullity": jacobiano_conjunto.shape[1] - rango,
    }
```

#### Comprobación de la linealización

Compara el residuo real perturbado con su aproximación lineal.

```python
def comprobar_linealizacion(
    pose,
    landmark,
    medicion,
    jacobiano_conjunto,
    incremento,
):
    """Compara el residuo real perturbado con su aproximación lineal."""

    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (5,):
        raise ValueError("El incremento conjunto debe tener cinco componentes.")

    evaluacion = evaluar_observacion(pose, landmark, medicion)
    prediccion_lineal = evaluacion["residual"] + jacobiano_conjunto @ incremento

    pose_nueva = validar_pose(pose + incremento[:3])
    landmark_nuevo = validar_landmark(landmark + incremento[3:])
    residual_real = evaluar_observacion(
        pose_nueva,
        landmark_nuevo,
        medicion,
    )["residual"]
    diferencia = residual_real - prediccion_lineal
    diferencia[1] = normalizar_angulo(diferencia[1])

    return {
        "increment": incremento.copy(),
        "linear_residual": prediccion_lineal,
        "true_residual": residual_real,
        "difference": diferencia,
        "error_norm": float(np.linalg.norm(diferencia)),
    }
```

### 6.5.45.5. Grafo y optimización

La optimización didáctica mantiene fija la pose y corrige únicamente el landmark mediante Levenberg-Marquardt.

#### Creación del grafo pose-landmark

Crea un grafo mínimo con una pose, un landmark y una observación.

```python
def crear_grafo_error_pose_landmark(medicion, covarianza, informacion):
    """Crea un grafo mínimo con una pose, un landmark y una observación."""

    medicion = validar_medicion_rango_rumbo(medicion)
    graph = nx.Graph()
    graph.graph.update(
        {
            "name": "Error de observación pose-landmark",
            "convention": "residual = prediction - measurement",
            "sensor_model": "range_bearing_2d",
            "extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        }
    )
    graph.add_node(
        "x0",
        node_type="pose",
        dimension=3,
        true_value=POSE_REAL.copy(),
        initial_estimate=POSE_ESTIMADA_INICIAL.copy(),
        estimate=POSE_ESTIMADA_INICIAL.copy(),
    )
    graph.add_node(
        "l0",
        node_type="landmark",
        dimension=2,
        true_value=LANDMARK_REAL.copy(),
        initial_estimate=LANDMARK_ESTIMADO_INICIAL.copy(),
        estimate=LANDMARK_ESTIMADO_INICIAL.copy(),
    )
    graph.add_edge(
        "x0",
        "l0",
        factor_name="obs_x0_l0",
        factor_type="range_bearing_observation",
        variables=("x0", "l0"),
        measurement=medicion.copy(),
        covariance=np.asarray(covarianza, dtype=float).copy(),
        information=np.asarray(informacion, dtype=float).copy(),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER},
        sensor_extrinsic=EXTRINSECA_SENSOR_REAL.copy(),
    )
    return graph
```

#### Incremento LM del landmark

Resuelve un paso LM para el landmark manteniendo fija la pose.

```python
def calcular_incremento_landmark_lm(
    jacobiano_landmark,
    residuo,
    informacion,
    damping,
):
    """Resuelve un paso LM para el landmark manteniendo fija la pose."""

    jacobiano_landmark = np.asarray(jacobiano_landmark, dtype=float)
    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    damping = float(damping)

    hessiana = jacobiano_landmark.T @ informacion @ jacobiano_landmark
    gradiente = jacobiano_landmark.T @ informacion @ residuo
    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)
    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]
    return {
        "increment": incremento,
        "hessian": hessiana,
        "gradient": gradiente,
        "damped_system": sistema,
    }
```

#### Optimización del landmark con pose fija

Optimiza el landmark con una pose fija mediante Levenberg-Marquardt.

```python
def optimizar_landmark_pose_fija(
    pose,
    landmark_inicial,
    medicion,
    informacion,
    max_iteraciones=MAX_ITERACIONES,
):
    """Optimiza el landmark con una pose fija mediante Levenberg-Marquardt."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark_inicial)
    medicion = validar_medicion_rango_rumbo(medicion)
    damping = LAMBDA_INICIAL
    historial = []
    convergencia = False

    for iteracion in range(int(max_iteraciones)):
        evaluacion = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        coste_antes = evaluacion["quadratic_cost"]
        jacobiano = calcular_jacobiano_landmark_analitico(pose, landmark)
        aceptado = False
        mejor = None

        for intento in range(12):
            paso = calcular_incremento_landmark_lm(
                jacobiano,
                evaluacion["residual"],
                informacion,
                damping,
            )
            candidato = validar_landmark(landmark + paso["increment"])
            evaluacion_candidata = completar_costes(
                evaluar_observacion(pose, candidato, medicion),
                informacion,
            )
            coste_candidato = evaluacion_candidata["quadratic_cost"]
            mejor = {
                "iteration": iteracion,
                "attempt": intento,
                "landmark_before": landmark.copy(),
                "landmark_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": float(np.linalg.norm(paso["increment"])),
                "residual_before": evaluacion["residual"].copy(),
                "residual_candidate": evaluacion_candidata["residual"].copy(),
                "accepted": coste_candidato < coste_antes,
                "hessian": paso["hessian"].copy(),
                "gradient": paso["gradient"].copy(),
            }
            if coste_candidato < coste_antes:
                landmark = candidato
                damping = max(damping * 0.30, 1e-12)
                aceptado = True
                break
            damping = min(damping * 10.0, 1e12)

        if mejor is None:
            raise RuntimeError("No se evaluó ningún intento LM.")

        evaluacion_despues = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        mejor.update(
            {
                "landmark_after": landmark.copy(),
                "cost_after": evaluacion_despues["quadratic_cost"],
                "range_error_after": evaluacion_despues["range_error"],
                "bearing_error_after": evaluacion_despues["bearing_error"],
                "accepted": aceptado,
                "damping_after": damping,
            }
        )
        historial.append(mejor)

        if not aceptado:
            break
        if mejor["step_norm"] < TOLERANCIA_INCREMENTO:
            convergencia = True
            break
        if abs(coste_antes - evaluacion_despues["quadratic_cost"]) < TOLERANCIA_COSTE:
            convergencia = True
            break

    return {
        "initial_landmark": validar_landmark(landmark_inicial),
        "optimized_landmark": landmark.copy(),
        "history": historial,
        "iterations": len(historial),
        "converged": convergencia,
        "initial_evaluation": completar_costes(
            evaluar_observacion(pose, landmark_inicial, medicion),
            informacion,
        ),
        "final_evaluation": completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        ),
    }
```

### 6.5.45.6. Experimentos complementarios y resultado

El programa también estudia sensibilidad, normalización angular y error de calibración extrínseca.

#### Casos de sensibilidad

Evalúa perturbaciones aisladas de pose y landmark.

```python
def crear_casos_sensibilidad(medicion, informacion):
    """Evalúa perturbaciones aisladas de pose y landmark."""

    casos = [
        (
            "estimación inicial",
            POSE_ESTIMADA_INICIAL,
            LANDMARK_ESTIMADO_INICIAL,
        ),
        (
            "solo error x de pose",
            POSE_REAL + np.array([0.30, 0.0, 0.0]),
            LANDMARK_REAL,
        ),
        (
            "solo error y de pose",
            POSE_REAL + np.array([0.0, -0.26, 0.0]),
            LANDMARK_REAL,
        ),
        (
            "solo error angular",
            POSE_REAL + np.array([0.0, 0.0, np.deg2rad(8.0)]),
            LANDMARK_REAL,
        ),
        (
            "solo error de landmark",
            POSE_REAL,
            LANDMARK_REAL + np.array([-0.32, 0.28]),
        ),
    ]
    resultados = []
    for nombre, pose, landmark in casos:
        pose = validar_pose(pose)
        evaluacion = completar_costes(
            evaluar_observacion(pose, landmark, medicion),
            informacion,
        )
        resultados.append(
            {
                "name": nombre,
                "pose": pose,
                "landmark": validar_landmark(landmark),
                "evaluation": evaluacion,
            }
        )
    return resultados
```

#### Caso del límite $-\pi/\pi$

Crea un caso donde la resta directa da 358° y el error real -2°.

```python
def crear_caso_normalizacion_angular():
    """Crea un caso donde la resta directa da 358° y el error real -2°."""

    medido = np.deg2rad(-179.0)
    predicho = np.deg2rad(179.0)
    crudo = predicho - medido
    normalizado = normalizar_angulo(crudo)
    return {
        "measured_bearing": medido,
        "predicted_bearing": predicho,
        "raw_error": crudo,
        "normalized_error": normalizado,
    }
```

#### Caso de calibración extrínseca

Compara la predicción con extrínseca correcta e incorrecta.

```python
def crear_caso_calibracion(medicion, informacion):
    """Compara la predicción con extrínseca correcta e incorrecta."""

    correcta = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            medicion,
            EXTRINSECA_SENSOR_REAL,
        ),
        informacion,
    )
    incorrecta = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            medicion,
            EXTRINSECA_SENSOR_ERRONEA,
        ),
        informacion,
    )
    return {
        "correct": correcta,
        "wrong": incorrecta,
        "true_extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        "wrong_extrinsic": EXTRINSECA_SENSOR_ERRONEA.copy(),
    }
```

#### Construcción del resultado completo

Construye y resume todo el ejemplo pose-landmark.

```python
def crear_resultado_error_pose_landmark():
    """Construye y resume todo el ejemplo pose-landmark."""

    mediciones = crear_medicion_rango_rumbo()
    covarianza = crear_covarianza_observacion()
    informacion = calcular_matriz_informacion(covarianza)
    graph = crear_grafo_error_pose_landmark(
        mediciones["measured"],
        covarianza,
        informacion,
    )

    evaluacion_real = completar_costes(
        evaluar_observacion(
            POSE_REAL,
            LANDMARK_REAL,
            mediciones["measured"],
        ),
        informacion,
    )
    evaluacion_inicial = completar_costes(
        evaluar_observacion(
            POSE_ESTIMADA_INICIAL,
            LANDMARK_ESTIMADO_INICIAL,
            mediciones["measured"],
        ),
        informacion,
    )

    jacobianos = comparar_jacobianos(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
    )
    observabilidad = {
        "joint": analizar_observabilidad_local(jacobianos["analytic_joint"]),
        "pose_only": analizar_observabilidad_local(jacobianos["analytic_pose"]),
        "landmark_only": analizar_observabilidad_local(
            jacobianos["analytic_landmark"]
        ),
    }
    linealizacion = comprobar_linealizacion(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
        jacobianos["analytic_joint"],
        np.array(
            [0.0008, -0.0006, np.deg2rad(0.025), 0.0007, -0.0005],
            dtype=float,
        ),
    )
    optimizacion = optimizar_landmark_pose_fija(
        POSE_ESTIMADA_INICIAL,
        LANDMARK_ESTIMADO_INICIAL,
        mediciones["measured"],
        informacion,
    )
    graph.nodes["l0"]["estimate"] = optimizacion["optimized_landmark"].copy()

    return {
        "graph": graph,
        "true_pose": POSE_REAL.copy(),
        "initial_pose": POSE_ESTIMADA_INICIAL.copy(),
        "true_landmark": LANDMARK_REAL.copy(),
        "initial_landmark": LANDMARK_ESTIMADO_INICIAL.copy(),
        "optimized_landmark": optimizacion["optimized_landmark"].copy(),
        "sensor_extrinsic": EXTRINSECA_SENSOR_REAL.copy(),
        "wrong_sensor_extrinsic": EXTRINSECA_SENSOR_ERRONEA.copy(),
        "measurement": mediciones["measured"].copy(),
        "ideal_measurement": mediciones["ideal"].copy(),
        "measurement_noise": mediciones["noise"].copy(),
        "covariance": covarianza,
        "information": informacion,
        "true_evaluation": evaluacion_real,
        "initial_evaluation": evaluacion_inicial,
        "optimized_evaluation": optimizacion["final_evaluation"],
        "jacobians": jacobianos,
        "observability": observabilidad,
        "linearization": linealizacion,
        "optimization": optimizacion,
        "sensitivity_cases": crear_casos_sensibilidad(
            mediciones["measured"],
            informacion,
        ),
        "angle_wrap": crear_caso_normalizacion_angular(),
        "calibration": crear_caso_calibracion(
            mediciones["measured"],
            informacion,
        ),
    }
```

### 6.5.45.7. Validaciones finales

Las validaciones comprueban transformaciones, geometría, jacobianos, costes, observabilidad y convergencia.

#### Validación de transformaciones

Comprueba consistencia entre transformaciones y coordenadas.

```python
def validar_transformaciones():
    """Comprueba consistencia entre transformaciones y coordenadas."""

    pose = np.array([1.2, -0.7, np.deg2rad(37.0)], dtype=float)
    punto = np.array([3.1, 2.4], dtype=float)
    recuperado = transformar_punto_local_a_global(
        pose,
        transformar_punto_global_a_local(pose, punto),
    )
    if not np.allclose(recuperado, punto, atol=1e-10):
        raise ValueError("Las transformaciones global-local no son inversas.")
    pose_recuperada = matriz_a_pose_se2(pose_a_matriz_se2(pose))
    if not np.allclose(pose_recuperada, pose, atol=1e-10):
        raise ValueError("La conversión pose-matriz no es reversible.")
```

#### Validación del grafo

Comprueba nodos, factor y metadatos del grafo.

```python
def validar_grafo(result):
    """Comprueba nodos, factor y metadatos del grafo."""

    graph = result["graph"]
    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El ejemplo debe utilizar un nx.Graph no dirigido.")
    if set(graph.nodes()) != {"x0", "l0"}:
        raise ValueError("El grafo debe contener x0 y l0.")
    if not graph.has_edge("x0", "l0"):
        raise ValueError("Debe existir el factor pose-landmark.")
    edge = graph.edges["x0", "l0"]
    if edge["factor_type"] != "range_bearing_observation":
        raise ValueError("El tipo de factor es incorrecto.")
    if edge["variables"] != ("x0", "l0"):
        raise ValueError("Las variables del factor son incorrectas.")
    if not np.allclose(
        edge["covariance"] @ edge["information"],
        np.eye(2),
        atol=1e-10,
    ):
        raise ValueError("ΣΩ debe ser la identidad.")
```

#### Validación de la geometría

Comprueba medición, predicción, residuos y normalización.

```python
def validar_geometria(result):
    """Comprueba medición, predicción, residuos y normalización."""

    medicion = validar_medicion_rango_rumbo(result["measurement"])
    ideal = validar_medicion_rango_rumbo(result["ideal_measurement"])
    if not np.allclose(medicion - ideal, result["measurement_noise"], atol=1e-12):
        diferencia = medicion - ideal
        diferencia[1] = normalizar_angulo(diferencia[1])
        if not np.allclose(diferencia, result["measurement_noise"], atol=1e-12):
            raise ValueError("El ruido de medición no coincide.")

    inicial = result["initial_evaluation"]
    if inicial["residual"].shape != (2,):
        raise ValueError("El residuo debe tener dos componentes.")
    if not (-np.pi <= inicial["bearing_error"] < np.pi):
        raise ValueError("El error angular debe estar normalizado.")
    convertido = cartesiano_a_rango_rumbo(
        rango_rumbo_a_cartesiano(inicial["prediction"])
    )
    if not np.allclose(convertido, inicial["prediction"], atol=1e-10):
        raise ValueError("Las representaciones no son coherentes.")

    wrap = result["angle_wrap"]
    if not np.isclose(np.rad2deg(wrap["raw_error"]), 358.0, atol=1e-10):
        raise ValueError("El caso angular crudo debe producir 358°.")
    if not np.isclose(
        np.rad2deg(wrap["normalized_error"]),
        -2.0,
        atol=1e-10,
    ):
        raise ValueError("El error angular normalizado debe ser -2°.")
```

#### Validación de jacobianos

Comprueba jacobianos y linealización local.

```python
def validar_jacobianos(result):
    """Comprueba jacobianos y linealización local."""

    jac = result["jacobians"]
    if jac["analytic_pose"].shape != (2, 3):
        raise ValueError("El jacobiano de pose debe tener forma 2x3.")
    if jac["analytic_landmark"].shape != (2, 2):
        raise ValueError("El jacobiano de landmark debe tener forma 2x2.")
    if jac["pose_max_error"] > 2e-6:
        raise ValueError("El jacobiano de pose no coincide con el numérico.")
    if jac["landmark_max_error"] > 2e-6:
        raise ValueError("El jacobiano de landmark no coincide con el numérico.")
    if result["linearization"]["error_norm"] > 2e-6:
        raise ValueError("La linealización local es demasiado imprecisa.")

    observabilidad = result["observability"]
    if observabilidad["joint"]["rank"] != 2:
        raise ValueError("El factor conjunto debe tener rango dos.")
    if observabilidad["joint"]["nullity"] != 3:
        raise ValueError("El factor conjunto debe tener nulidad tres.")
    if observabilidad["pose_only"]["nullity"] != 1:
        raise ValueError("La pose sola debe conservar una dirección no observable.")
    if observabilidad["landmark_only"]["nullity"] != 0:
        raise ValueError("El landmark con pose fija debe ser observable localmente.")
```

#### Validación de costes

Comprueba covarianza, información, Mahalanobis y Huber.

```python
def validar_costes(result):
    """Comprueba covarianza, información, Mahalanobis y Huber."""

    covarianza = result["covariance"]
    informacion = result["information"]
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    if not np.allclose(covarianza @ informacion, np.eye(2), atol=1e-10):
        raise ValueError("La información debe ser la inversa.")

    evaluacion = result["initial_evaluation"]
    if evaluacion["mahalanobis"] < 0.0:
        raise ValueError("Mahalanobis no puede ser negativo.")
    if not np.isclose(
        np.sum(evaluacion["contributions"]),
        evaluacion["mahalanobis"],
        atol=1e-10,
    ):
        raise ValueError("Las contribuciones no suman Mahalanobis.")
    if not (0.0 <= evaluacion["huber_weight"] <= 1.0):
        raise ValueError("El peso robusto debe pertenecer a [0,1].")
```

#### Validación de la optimización

Comprueba que la corrección del landmark reduce el residuo.

```python
def validar_optimizacion(result):
    """Comprueba que la corrección del landmark reduce el residuo."""

    opt = result["optimization"]
    inicial = opt["initial_evaluation"]
    final = opt["final_evaluation"]
    if final["quadratic_cost"] >= inicial["quadratic_cost"]:
        raise ValueError("La optimización debe reducir el coste.")
    if np.linalg.norm(final["residual"]) > 1e-8:
        raise ValueError("El residuo final debe ser prácticamente cero.")
    if opt["iterations"] < 2:
        raise ValueError("Se esperan varias iteraciones didácticas.")
    costes = [
        entrada["cost_after"]
        for entrada in opt["history"]
        if entrada["accepted"]
    ]
    if any(b >= a for a, b in zip(costes[:-1], costes[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

#### Validación completa

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(result, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_transformaciones()
    validar_grafo(result)
    validar_geometria(result)
    validar_jacobianos(result)
    validar_costes(result)
    validar_optimizacion(result)

    if len(states) < 70:
        raise ValueError("La animación necesita al menos setenta estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")

    inicial = result["initial_evaluation"]
    final = result["optimized_evaluation"]
    calibracion = result["calibration"]
    return {
        "node_count": result["graph"].number_of_nodes(),
        "factor_count": result["graph"].number_of_edges(),
        "state_count": len(states),
        "initial_range_prediction": inicial["prediction"][0],
        "measured_range": inicial["measurement"][0],
        "initial_range_error": inicial["range_error"],
        "initial_bearing_prediction_deg": np.rad2deg(inicial["prediction"][1]),
        "measured_bearing_deg": np.rad2deg(inicial["measurement"][1]),
        "initial_bearing_error_deg": np.rad2deg(inicial["bearing_error"]),
        "initial_cartesian_error": inicial["cartesian_residual_norm"],
        "initial_mahalanobis": inicial["mahalanobis"],
        "initial_quadratic_cost": inicial["quadratic_cost"],
        "initial_huber_cost": inicial["huber_cost"],
        "initial_huber_weight": inicial["huber_weight"],
        "final_range_error": final["range_error"],
        "final_bearing_error_deg": np.rad2deg(final["bearing_error"]),
        "final_quadratic_cost": final["quadratic_cost"],
        "optimization_iterations": result["optimization"]["iterations"],
        "optimization_converged": result["optimization"]["converged"],
        "pose_jacobian_error": result["jacobians"]["pose_max_error"],
        "landmark_jacobian_error": result["jacobians"]["landmark_max_error"],
        "linearization_error": result["linearization"]["error_norm"],
        "joint_rank": result["observability"]["joint"]["rank"],
        "joint_nullity": result["observability"]["joint"]["nullity"],
        "pose_only_rank": result["observability"]["pose_only"]["rank"],
        "pose_only_nullity": result["observability"]["pose_only"]["nullity"],
        "landmark_only_rank": result["observability"]["landmark_only"]["rank"],
        "landmark_only_nullity": result["observability"]["landmark_only"]["nullity"],
        "wrap_raw_deg": np.rad2deg(result["angle_wrap"]["raw_error"]),
        "wrap_normalized_deg": np.rad2deg(
            result["angle_wrap"]["normalized_error"]
        ),
        "correct_calibration_cost": calibracion["correct"]["quadratic_cost"],
        "wrong_calibration_cost": calibracion["wrong"]["quadratic_cost"],
    }
```

---

### Resultados calculados

#### Estado geométrico

| Variable | Valor |
|---|---|
| Pose real | `(0.900000 m, 1.200000 m, 25.000000°)` |
| Pose estimada | `(1.180000 m, 1.000000 m, 32.000000°)` |
| Landmark real | `(5.000000 m, 4.200000 m)` |
| Landmark inicial | `(4.720000 m, 4.480000 m)` |
| Landmark optimizado | `(4.765039431 m, 4.507365426 m)` |
| Extrínseca correcta | `(0.280000 m, 0.060000 m, 5.000000°)` |
| Extrínseca errónea | `(0.360000 m, -0.020000 m, 8.000000°)` |

#### Medición y predicción

| Magnitud | Rango | Rumbo |
|---|---:|---:|
| Medición ideal | `4.794035463 m` | `6.139358319°` |
| Medición con ruido | `4.729035463 m` | `7.389358319°` |
| Predicción inicial | `4.677722481 m` | `7.535742771°` |
| Predicción final | `4.729035463 m` | `7.389358319°` |

```text
error de distancia inicial:
-0.051312982 m

error angular inicial:
0.146384452°

residuo cartesiano:
(-0.052439013,
 0.005250405) m

norma cartesiana:
0.052701204 m
```

#### Covarianza, información y coste


```math
\Sigma=
\begin{bmatrix}
0.014400000000&0\\
0&0.001474348312
\end{bmatrix}
```

```math
\Omega=
\begin{bmatrix}
69.444444444&0\\
0&678.265774796
\end{bmatrix}
```

| Componente | Contribución de Mahalanobis |
|---|---:|
| Rango | `0.182848759099` |
| Rumbo | `0.004427356968` |
| Total | `0.187276116068` |

```text
coste cuadrático:
0.093638058034

peso de Huber:
1.000000000000

coste de Huber:
0.093638058034
```

El residuo inicial se encuentra dentro de la región cuadrática de Huber.

#### Jacobianos


```math
J_x=
\begin{bmatrix}
-0.712813063&-0.701354074&-0.002203964\\
0.149934947&-0.152384641&-1.061215248
\end{bmatrix}
```

```math
J_l=
\begin{bmatrix}
0.712813063&0.701354074\\
-0.149934947&0.152384641
\end{bmatrix}
```

```text
error máximo pose analítico-numérico:
2.811003207981e-09

error máximo landmark analítico-numérico:
2.811003096959e-09

error de linealización:
2.728737525355e-08
```

#### Observabilidad local

| Variables | Forma | Rango | Nulidad |
|---|---:|---:|---:|
| Pose y landmark | `(2, 5)` | `2` | `3` |
| Solo pose | `(2, 3)` | `2` | `1` |
| Solo landmark | `(2, 2)` | `2` | `0` |

Una única observación proporciona dos restricciones.

Con pose fija, las dos coordenadas del landmark quedan localmente observables.

Con pose y landmark variables permanecen tres direcciones no observables.

#### Optimización

| Iteración | Coste antes | Coste después | Error de rango | Error angular | Norma del paso | $\lambda$ |
|---:|---:|---:|---:|---:|---:|---:|
| `1` | `9.363805803385e-02` | `3.621280893102e-07` | `-2.208795115610e-05 m` | `1.827954820808e-03°` | `5.264566668871e-02` | `1.000000000000e-03` |
| `2` | `3.621280893102e-07` | `8.598277231921e-14` | `-2.626296513597e-09 m` | `9.110405765133e-07°` | `1.524074764676e-04` | `3.000000000000e-04` |
| `3` | `8.598277231921e-14` | `1.880941817074e-21` | `-2.087219286295e-13 m` | `1.348809629315e-10°` | `7.522949199143e-08` | `9.000000000000e-05` |

| Magnitud | Inicial | Final |
|---|---:|---:|
| Error de distancia | `-5.131298209062e-02 m` | `-2.087219286295e-13 m` |
| Error angular | `1.463844517914e-01°` | `1.348809629315e-10°` |
| Norma cartesiana | `5.270120385541e-02 m` | `1.113465558649e-11 m` |
| Coste | `9.363805803385e-02` | `1.880941817074e-21` |

La pose permanece fija.

El landmark se desplaza hasta que la predicción coincide con la medición.

#### Casos de sensibilidad

| Caso | Error de rango | Error angular | Coste | Peso Huber |
|---|---:|---:|---:|---:|
| estimación inicial | `-0.051312982 m` | `0.146384452°` | `0.093638058` | `1.000000000` |
| solo error x de pose | `-0.173838270 m` | `0.975947061°` | `1.147692602` | `1.000000000` |
| solo error y de pose | `0.222789049 m` | `1.180240114°` | `1.867337646` | `1.000000000` |
| solo error angular | `0.068616025 m` | `-9.725328690°` | `9.934347379` | `0.560861126` |
| solo error de landmark | `-0.010027161 m` | `3.793335575°` | `1.489998835` | `1.000000000` |

El caso de error angular es el que más incrementa el coste ponderado y activa una reducción del peso robusto.

#### Normalización angular


```text
rumbo medido:
-179.000000000°

rumbo predicho:
179.000000000°

resta directa:
358.000000000°

error normalizado:
-2.000000000°
```

La resta directa produce $358^\circ$, pero la diferencia geométrica correcta es $-2^\circ$.

#### Calibración extrínseca

| Modelo | Rango predicho | Rumbo predicho | Error de rango | Error angular | Coste |
|---|---:|---:|---:|---:|---:|
| Extrínseca correcta | `4.794035463 m` | `6.139358319°` | `0.065000000 m` | `-1.250000000°` | `0.308116678145` |
| Extrínseca errónea | `4.731931055 m` | `4.276992382°` | `0.002895592 m` | `-3.112365937°` | `1.000995850552` |

La extrínseca incorrecta aumenta el coste sin cambiar la pose ni el landmark.

Esto permite distinguir un error del estado de un error de calibración.

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Nodos | `2` |
| Factores | `1` |
| Estados didácticos | `91` |
| Rango medido | `4.729035463 m` |
| Rango predicho | `4.677722481 m` |
| Error de rango | `-0.051312982 m` |
| Rumbo medido | `7.389358319°` |
| Rumbo predicho | `7.535742771°` |
| Error angular | `0.146384452°` |
| Error cartesiano | `0.052701204 m` |
| Mahalanobis inicial | `0.187276116068` |
| Coste inicial | `0.093638058034` |
| Coste final | `1.880941817074e-21` |
| Iteraciones | `3` |
| Convergencia | `sí` |
| Error jacobiano pose | `2.811003207981e-09` |
| Error jacobiano landmark | `2.811003096959e-09` |
| Error de linealización | `2.728737525355e-08` |
| Rango conjunto | `2` |
| Nulidad conjunta | `3` |
| Resta angular cruda | `358.000000000°` |
| Error angular normalizado | `-2.000000000°` |
| Coste con calibración correcta | `0.308116678145` |
| Coste con calibración errónea | `1.000995850552` |

La idea central del código es:

```text
el sensor genera una medición

el estado genera una predicción

la diferencia normalizada genera el residuo

la covarianza pondera metros y radianes

los jacobianos describen sensibilidad

la optimización reduce el residuo
modificando las variables permitidas
```

---

### 6.5.46. Resultado visual

![Error pose-landmark: medición, predicción y residuo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/05_error_pose_landmark.png)

La figura resume el ejemplo en tres zonas.

#### Geometría global

Se muestran:

- la pose real;
- la pose estimada;
- la orientación del robot;
- la posición del sensor;
- el landmark real;
- el landmark inicialmente estimado;
- el vector medido;
- el vector predicho.

La distancia y el rumbo parten del sensor, no del centro del robot, porque existe una extrínseca robot-sensor.

#### Medición frente a predicción

La medición es:

```text
r = 4.729035 m

β = 7.389358°
```

La predicción inicial es:

```text
r̂ = 4.677722 m

β̂ = 7.535743°
```

La diferencia radial produce:

```text
error de distancia:
-0.051313 m
```

La diferencia entre ambos ángulos produce:

```text
error angular:
+0.146384°
```

#### Residuo y coste

La figura también muestra:

- el residuo rango-rumbo;
- el residuo cartesiano;
- la elipse de incertidumbre;
- las contribuciones de Mahalanobis;
- el coste;
- las dimensiones y rangos de los jacobianos.

El mensaje visual es:

```text
medición:
lo observado por el sensor

predicción:
lo esperado según el estado

residuo:
la diferencia entre ambas

coste:
la diferencia ponderada
por la incertidumbre
```

---

### 6.5.47. Vídeo o demostración visual

[05_error_pose_landmark.webm](https://github.com/user-attachments/assets/7c9985c2-0628-4f9d-8fb9-bf68b3350b97)

El vídeo muestra el proceso completo desde la creación del factor hasta la corrección final.

Primero aparecen:

```text
x0:
pose

l0:
landmark
```

Después se añade la observación:

```text
x0 ───────── l0
      (r, β)
```

La animación presenta la geometría real, la extrínseca del sensor y la medición con ruido.

A continuación aparece el estado estimado y se calcula la predicción.

Se comparan:

```text
distancia medida

distancia predicha

rumbo medido

rumbo predicho
```

El error radial y el error angular se resaltan por separado.

Después se forma:

```math
e=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
```

La covarianza explica cómo se combinan metros y radianes.

La animación calcula:

```math
s=e^T\Omega e
```

y:

```math
F=\frac{1}{2}s
```

También muestra el límite angular:

```text
medición:
-179°

predicción:
+179°

resta directa:
358°

error normalizado:
-2°
```

Después aparecen:

```text
J_pose:
2 × 3

J_landmark:
2 × 2

J_conjunto:
2 × 5
```

Las perturbaciones didácticas muestran cómo cambia el residuo al:

- desplazar la pose en x;
- desplazar la pose en y;
- girar la pose;
- mover el landmark.

La sección de observabilidad explica que una observación aporta dos restricciones para cinco variables conjuntas.

Finalmente, la pose se mantiene fija y el landmark se optimiza.

| Iteración | Coste | Error de rango | Error angular |
|---:|---:|---:|---:|
| `0` | `9.363805803385e-02` | `-5.131298209062e-02 m` | `1.463844517914e-01°` |
| `1` | `3.621280893102e-07` | `-2.208795115610e-05 m` | `1.827954820808e-03°` |
| `2` | `8.598277231921e-14` | `-2.626296513597e-09 m` | `9.110405765133e-07°` |
| `3` | `1.880941817074e-21` | `-2.087219286295e-13 m` | `1.348809629315e-10°` |

Durante esta fase:

```text
la pose permanece fija

el landmark se desplaza

la predicción se aproxima a la medición

el residuo converge a cero
```

El vídeo termina comparando la extrínseca correcta y la errónea.

El mensaje final es:

```text
la medición procede del sensor

la predicción procede del estado

el residuo cuantifica la discrepancia

la incertidumbre determina su importancia

los jacobianos permiten corregir el estado
```

---

### 6.5.48. Resumen rápido

- Una observación relaciona una pose con un landmark.
- La medición procede del sensor.
- La predicción procede del estado estimado.
- La función de observación se escribe como \(h(x_i,l_j)\).
- El residuo compara predicción y medición.
- En este apartado se utiliza predicción menos medición.
- El signo contrario también es válido si se usa coherentemente.
- La diferencia global es \(l_j-p_i\).
- El rango es la norma de esa diferencia.
- La dirección global se obtiene con `atan2`.
- El rumbo resta la orientación del robot.
- El rumbo debe normalizarse.
- El error de distancia se expresa en metros.
- El error angular se expresa en radianes.
- Metros y radianes no deben compararse sin ponderación.
- La covarianza representa incertidumbre.
- La información es la inversa de la covarianza.
- Mahalanobis normaliza cada componente.
- El coste cuadrático es \(e^T\Omega e/2\).
- Una observación cartesiana usa coordenadas locales.
- La predicción cartesiana utiliza \(R^T(l-p)\).
- El marco del sensor puede diferir del marco del robot.
- La extrínseca debe incluirse en la predicción.
- Una calibración incorrecta genera residuos sistemáticos.
- La calibración puede incluirse como variable.
- El jacobiano expresa sensibilidad.
- El factor depende de una pose.
- También puede depender de un landmark variable.
- Un landmark conocido no recibe incrementos.
- Un landmark desconocido se optimiza.
- El rango no depende directamente de la orientación.
- El rumbo sí depende de la orientación.
- Cerca de rango cero el rumbo es inestable.
- Los landmarks lejanos amplifican errores angulares.
- Varias observaciones aportan redundancia.
- La asociación de datos debe ser correcta.
- Una asociación falsa produce un outlier.
- Los kernels robustos limitan outliers.
- Huber es cuadrático cerca de cero.
- El error visual equivalente es el de reproyección.
- Bundle adjustment suma errores pose-landmark.
- Los jacobianos pueden calcularse analíticamente.
- También pueden validarse numéricamente.
- La linealización es local.
- La covarianza debe usar unidades coherentes.
- Los ángulos deben trabajar en radianes internamente.
- La medición y la predicción deben compartir marco.
- Conviene guardar cada componente por separado.
- La figura debe mostrar distancia y ángulo.
- El residuo guía la optimización.

---

### 6.5.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa las observaciones dentro del problema SLAM |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Compara factores pose-pose con factores pose-landmark |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | Utiliza la misma idea de medición, predicción y residuo |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam) | Introduce las variables y observaciones pose-landmark |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta la observación como factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la estructura general del residuo |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Convierte el residuo en objetivo |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Pondera distancia y ángulo |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Reduce los residuos iterativamente |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Explica los bloques pose y landmark |
| Calibración extrínseca | Relaciona el marco del robot y el sensor |
| Calibración intrínseca | Afecta a la predicción visual |
| Geometría 2D | Define rango, rumbo y transformaciones |
| Visión por computador | Utiliza error de reproyección |
| OpenCV | Proporciona proyección, calibración y detección |
| AprilTags | Generan observaciones de referencias identificables |
| Bundle adjustment | Optimiza poses y landmarks mediante reproyección |
| Asociación de datos | Decide qué landmark produce la observación |
| RANSAC | Rechaza asociaciones geométricamente incompatibles |
| Kernels robustos | Reducen la influencia de outliers |
| LiDAR | Produce rango, rumbo y posiciones locales |
| Sensores de profundidad | Proporcionan geometría 3D |
| Mapas semánticos | Añaden observaciones de objetos |
| Complemento de Schur | Elimina landmarks en sistemas grandes |
| Optimización de landmarks | Ajusta referencias desconocidas |

---

### 6.5.50. Siguiente lectura recomendada

Después de comprender el error pose-landmark, la continuidad natural es:

```text
pose y landmark
→ predicción

sensor
→ medición

predicción y medición
→ residuo

residuo y covarianza
→ coste

coste
→ jacobianos

jacobianos
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **Jacobianos de observaciones pose-landmark**  
   Para derivar la sensibilidad respecto a pose y landmark.

2. **Optimización conjunta de poses y landmarks**  
   Para aplicar Gauss-Newton o Levenberg-Marquardt.

3. **Error de reproyección**  
   Para trasladar la misma idea a cámaras.

4. **Calibración extrínseca**  
   Para incluir la transformación entre robot y sensor.

5. **Calibración intrínseca**  
   Para modelar correctamente la proyección visual.

6. **Funciones robustas**  
   Para limitar observaciones incorrectas.

7. **Asociación de datos**  
   Para determinar qué landmark corresponde a cada medición.

8. **Bundle adjustment**  
   Para optimizar grandes conjuntos de cámaras y puntos 3D.

> **Idea de continuidad:**  
> El error pose-landmark convierte una relación geométrica en una cantidad optimizable. La medición describe lo que percibe el sensor, la predicción describe lo que debería percibir según la pose y el mapa, y el residuo cuantifica la discrepancia. Al ponderarlo con su incertidumbre y linealizarlo mediante jacobianos, puede incorporarse a un sistema global que corrija simultáneamente la trayectoria y los landmarks.

---

<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

La asociación de datos es el proceso de decidir qué elemento del mapa ha producido cada observación actual.

El robot puede detectar:

- una esquina;
- un punto visual;
- una etiqueta;
- una baliza;
- un plano;
- una línea;
- un reflector;
- un objeto semántico;
- una región de una nube de puntos;
- un lugar completo.

La pregunta fundamental es:

```text
¿esta observación corresponde
a un landmark ya conocido,

a un lugar visto anteriormente,

a un elemento nuevo,

o a una detección falsa?
```

Si una observación actual es:

```math
z_k
```

y los landmarks almacenados son:

```math
L=
\left\{
l_0,l_1,\ldots,l_M
\right\}
```

la asociación busca una correspondencia:

```math
c_k
\in
\left\{
0,1,\ldots,M,\varnothing
\right\}
```

donde:

```math
c_k=j
```

significa que la observación procede del landmark:

```math
l_j
```

y:

```math
c_k=\varnothing
```

significa que no se ha asociado con ningún landmark existente.

La decisión no debe basarse únicamente en el parecido visual.

También debe comprobar:

- compatibilidad geométrica;
- incertidumbre;
- visibilidad;
- consistencia temporal;
- restricciones uno-a-uno;
- coherencia con otras asociaciones;
- presencia de outliers.

```mermaid
flowchart LR
    Z["Observaciones actuales"]
    D["Descriptores y atributos"]
    C["Candidatos del mapa"]
    G["Gating geométrico"]
    M["Matching"]
    V["Verificación conjunta"]
    A["Asociaciones aceptadas"]
    R["Rechazos y elementos nuevos"]
    F["Factores del grafo"]
    O["Optimización"]

    Z --> D
    D --> C
    C --> G
    G --> M
    M --> V
    V --> A
    V --> R
    A --> F
    F --> O

    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

La idea central es:

```text
detectar
no significa
identificar

parecerse
no significa
ser el mismo landmark

una asociación aceptada
crea una restricción

una asociación falsa
puede deformar todo el mapa
```

---

### 6.6.1. Idea central

Una observación solo se convierte en una restricción útil cuando se conoce qué variable del mapa representa.

La asociación de datos conecta:

```text
front-end:
detección, descripción y matching

con

back-end:
factores, residuos y optimización
```

El front-end propone correspondencias.

El back-end asume que esas correspondencias representan relaciones físicas reales.

Por ello, una asociación falsa puede ser más peligrosa que una medición ligeramente ruidosa.

---

### 6.6.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir asociación de datos;
2. distinguir detección e identificación;
3. distinguir observación y landmark;
4. representar una hipótesis de asociación;
5. reconocer una observación no asociada;
6. decidir cuándo crear un landmark nuevo;
7. distinguir asociación local y global;
8. explicar el papel de los descriptores;
9. comparar distancia euclídea y Mahalanobis;
10. construir una innovación geométrica;
11. calcular la covarianza de innovación;
12. aplicar gating;
13. interpretar un umbral estadístico;
14. generar candidatos;
15. ordenar candidatos por coste;
16. aplicar vecino más cercano;
17. aplicar vecino más cercano mutuo;
18. interpretar el ratio entre candidatos;
19. construir una matriz de costes;
20. formular un matching bipartito;
21. imponer restricciones uno-a-uno;
22. comprender el algoritmo húngaro;
23. representar asignaciones nulas;
24. distinguir asociación correcta;
25. distinguir asociación dudosa;
26. distinguir asociación falsa;
27. comprender aliasing perceptual;
28. comprender la consistencia temporal;
29. comprender la consistencia conjunta;
30. explicar RANSAC;
31. relacionar matching visual y geometría epipolar;
32. relacionar asociación y PnP;
33. relacionar asociación y error de reproyección;
34. explicar correspondencias en ICP;
35. explicar correspondencias en scan matching;
36. relacionar asociación y loop closure;
37. comprender asociaciones probabilísticas;
38. comprender PDA y JPDA;
39. comprender múltiples hipótesis;
40. interpretar JCBB;
41. reconocer objetos dinámicos;
42. utilizar información semántica;
43. comprender el papel de kernels robustos;
44. reconocer errores comunes;
45. preparar el código del apartado;
46. interpretar una figura de asociaciones;
47. planificar una animación;
48. evaluar asociaciones mediante métricas;
49. conectar el tema con ORB-SLAM3 y OpenCV;
50. preparar la optimización posterior.

---

### 6.6.3. Qué es una asociación

Una asociación es una hipótesis que relaciona una observación actual con una entidad almacenada.

```math
z_k
\longleftrightarrow
l_j
```

Puede representarse mediante:

```math
c_k=j
```

También puede asociar dos observaciones de instantes distintos:

```math
z_k^{(t)}
\longleftrightarrow
z_m^{(t-1)}
```

o dos lugares:

```math
\mathcal{I}_t
\longleftrightarrow
\mathcal{I}_r
```

La escala de la asociación depende del sistema.

---

### 6.6.4. Detección no es asociación

La detección responde:

```text
¿hay una característica observable?
```

La asociación responde:

```text
¿qué característica del mapa es?
```

Ejemplo:

```text
detección:
se ha encontrado una esquina

asociación:
esa esquina corresponde a l17
```

Un detector puede funcionar correctamente aunque la asociación posterior sea errónea.

---

### 6.6.5. Observación y entidad del mapa

La observación actual puede almacenar:

```text
posición en imagen

posición local

rango

rumbo

descriptor

escala

orientación visual

clase semántica

marca temporal

incertidumbre
```

El landmark puede almacenar:

```text
posición estimada

descriptor de referencia

historial de observaciones

clase

calidad

incertidumbre

estado activo o inactivo
```

La asociación compara atributos compatibles de ambos elementos.

---

### 6.6.6. Resultados posibles

Una observación puede producir cuatro resultados principales.

#### Asociación correcta

```math
z_k
\rightarrow
l_j
```

y ambos representan el mismo elemento físico.

#### Asociación dudosa

Existen varios candidatos plausibles y la evidencia no permite decidir con seguridad.

#### Asociación falsa

La observación se conecta a un landmark diferente del que la produjo.

#### Observación nueva o no asociada

```math
z_k
\rightarrow
\varnothing
```

Puede crear un nuevo landmark, permanecer pendiente o descartarse.

---

### 6.6.7. Hipótesis de asociación

Para una observación:

```math
z_k
```

puede construirse un conjunto de hipótesis:

```math
\mathcal{H}_k
=
\left\{
h_{k0},
h_{k1},
\ldots,
h_{kM},
h_{k\varnothing}
\right\}
```

Cada hipótesis puede tener:

- coste;
- probabilidad;
- distancia descriptiva;
- error geométrico;
- número de inliers;
- compatibilidad temporal.

La decisión selecciona una hipótesis o conserva varias.

---

### 6.6.8. Asociación local y global

#### Asociación local

Compara observaciones entre instantes cercanos.

Ejemplos:

- seguimiento de puntos entre dos imágenes;
- correspondencias entre escaneos consecutivos;
- seguimiento de objetos;
- optical flow.

#### Asociación global

Compara la observación actual con una base amplia de landmarks o lugares.

Ejemplos:

- relocalización;
- loop closure;
- búsqueda en un mapa previo;
- reconocimiento de lugar.

La asociación global es más sensible al aliasing perceptual.

---

### 6.6.9. Identidad explícita

Algunos landmarks contienen una identidad directamente observable.

Ejemplos:

- AprilTags;
- códigos QR;
- balizas numeradas;
- transmisores con identificador;
- señales artificiales codificadas.

En estos casos, la asociación puede comenzar con:

```math
\operatorname{id}(z_k)
=
\operatorname{id}(l_j)
```

Aun así, conviene verificar la geometría y la consistencia temporal.

---

### 6.6.10. Landmarks anónimos

Muchos landmarks no tienen identidad explícita.

Ejemplos:

- esquinas visuales;
- puntos ORB;
- planos;
- reflectores;
- segmentos;
- puntos de una nube.

La identidad debe inferirse mediante:

```text
apariencia

proximidad

geometría

historial

contexto
```

---

### 6.6.11. Asociación mediante descriptores

Una observación visual puede tener descriptor:

```math
d_k
```

El landmark almacenado puede tener:

```math
d_j
```

Se calcula una distancia:

```math
D_{kj}
=
D(d_k,d_j)
```

Cuanto menor sea la distancia, mayor es el parecido.

Para descriptores reales puede utilizarse distancia euclídea.

Para descriptores binarios puede utilizarse distancia de Hamming.

---

### 6.6.12. Parecido visual y geometría

Una distancia descriptiva pequeña no garantiza identidad física.

Dos lugares diferentes pueden tener:

- texturas parecidas;
- patrones repetidos;
- ventanas iguales;
- pasillos simétricos;
- objetos de la misma clase;
- iluminación similar.

Por ello se recomienda:

```text
apariencia
→ propone candidatos

geometría
→ verifica candidatos
```

---

### 6.6.13. Predicción de observación

Para una pose estimada:

```math
x_i
```

y un landmark:

```math
l_j
```

la observación predicha es:

```math
\hat z_{ij}
=
h(x_i,l_j)
```

La medición actual es:

```math
z_k
```

La innovación o residuo candidato puede escribirse como:

```math
\nu_{kj}
=
z_k-\hat z_{ij}
```

La convención de signo puede invertirse si se utiliza coherentemente.

---

### 6.6.14. Compatibilidad geométrica

Una asociación es geométricamente plausible si la medición es compatible con la predicción.

En rango-rumbo:

```math
\nu_{kj}
=
\begin{bmatrix}
r_k-\hat r_{ij}\\
\operatorname{wrap}
\left(
\beta_k-\hat\beta_{ij}
\right)
\end{bmatrix}
```

Una diferencia pequeña en distancia y ángulo favorece la asociación.

---

### 6.6.15. Incertidumbre de innovación

La innovación no debe evaluarse sin considerar incertidumbre.

Una aproximación lineal es:

```math
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R_k
```

donde:

- $\Sigma_x$ es la incertidumbre de la pose;
- $\Sigma_l$ es la incertidumbre del landmark;
- $R_k$ es la covarianza de la medición;
- $H_x$ y $H_l$ son jacobianos.

Una predicción incierta admite una región de compatibilidad mayor.

---

### 6.6.16. Distancia de Mahalanobis

La compatibilidad normalizada se calcula mediante:

```math
d_{kj}^2
=
\nu_{kj}^T
S_{kj}^{-1}
\nu_{kj}
```

Esta distancia:

- combina componentes con unidades distintas;
- tiene en cuenta correlaciones;
- adapta el criterio a la incertidumbre;
- permite utilizar umbrales estadísticos.

---

### 6.6.17. Gating

El *gating* elimina candidatos claramente incompatibles.

Una asociación pasa el gate si:

```math
d_{kj}^2
\le
\gamma
```

El umbral:

```math
\gamma
```

depende de:

- la dimensión de la medición;
- el nivel de confianza;
- el modelo estadístico;
- el coste de aceptar falsos candidatos.

Los candidatos fuera del gate no continúan a fases más costosas.

---

### 6.6.18. Región de gating

Para una observación 2D con incertidumbre gaussiana, el gate puede representarse como una elipse.

```math
\nu^T
S^{-1}
\nu
=
\gamma
```

Landmarks dentro de la elipse son candidatos geométricos.

Landmarks fuera de ella se rechazan.

```text
gate pequeño:
menos falsos candidatos
más asociaciones perdidas

gate grande:
más candidatos
más riesgo de confusión
```

---

### 6.6.19. Vecino más cercano euclídeo

El criterio más sencillo selecciona:

```math
j^*
=
\arg\min_j
\left\|
z_k-\hat z_{ij}
\right\|_2
```

Es fácil de implementar.

Sin embargo, puede fallar cuando:

- las componentes tienen unidades diferentes;
- la incertidumbre es anisótropa;
- existen correlaciones;
- hay varios candidatos cercanos;
- la pose es incierta.

---

### 6.6.20. Vecino más cercano de Mahalanobis

Un criterio más adecuado selecciona:

```math
j^*
=
\arg\min_j
d_{kj}^2
```

sujeto a:

```math
d_{kj^*}^2
\le
\gamma
```

La asociación se acepta únicamente si el mejor candidato también es compatible.

---

### 6.6.21. Coste combinado

Puede combinarse información descriptiva y geométrica:

```math
C_{kj}
=
\lambda_d
\tilde D_{kj}
+
\lambda_g
\tilde d_{kj}^2
+
\lambda_s
C_{kj}^{\mathrm{sem}}
+
\lambda_t
C_{kj}^{\mathrm{temp}}
```

donde las cantidades con tilde están normalizadas.

El coste total puede incluir:

```text
descriptor

geometría

clase semántica

consistencia temporal

calidad del landmark
```

Los pesos deben elegirse con cuidado.

---

### 6.6.22. Matriz de costes

Con varias observaciones y landmarks se construye:

```math
C=
\begin{bmatrix}
C_{00}&C_{01}&\cdots&C_{0M}\\
C_{10}&C_{11}&\cdots&C_{1M}\\
\vdots&\vdots&\ddots&\vdots\\
C_{K0}&C_{K1}&\cdots&C_{KM}
\end{bmatrix}
```

Cada fila representa una observación.

Cada columna representa un landmark.

Los candidatos fuera del gate pueden asignarse a:

```math
+\infty
```

o a un coste muy grande.

---

### 6.6.23. Matching bipartito

Las observaciones y los landmarks forman dos conjuntos.

```text
observaciones:
z0, z1, z2, ...

landmarks:
l0, l1, l2, ...
```

Una arista candidata representa una asociación posible.

El objetivo es seleccionar un conjunto de aristas compatible.

Esto puede formularse como un problema de matching bipartito.

---

### 6.6.24. Restricción uno-a-uno

En muchos sensores, una observación no debe asociarse simultáneamente a dos landmarks.

También puede exigirse que un landmark genere como máximo una observación en el mismo instante.

Con variables binarias:

```math
a_{kj}\in\{0,1\}
```

se imponen:

```math
\sum_j a_{kj}\le1
```

```math
\sum_k a_{kj}\le1
```

Estas restricciones evitan duplicidades locales.

---

### 6.6.25. Problema de asignación

El matching global puede formularse como:

```math
\min_A
\sum_k\sum_j
a_{kj}C_{kj}
```

sujeto a las restricciones uno-a-uno.

Esto evita que varias observaciones seleccionen de forma independiente el mismo landmark solo porque tiene el menor coste individual.

---

### 6.6.26. Algoritmo húngaro

El algoritmo húngaro resuelve el problema de asignación lineal.

Resulta útil cuando:

- existe una matriz de costes;
- las asociaciones son uno-a-uno;
- se desea minimizar el coste global;
- el número de observaciones es manejable.

El resultado global puede diferir del vecino más cercano aplicado fila a fila.

---

### 6.6.27. Asignaciones nulas

No todas las observaciones deben asociarse.

Se pueden añadir columnas ficticias:

```text
nuevo landmark

observación no válida

asociación pendiente
```

También pueden añadirse filas ficticias para landmarks no observados.

El coste de la asignación nula controla cuándo es preferible no asociar.

---

### 6.6.28. Ratio entre primer y segundo candidato

Supongamos que las dos mejores distancias descriptivas son:

```math
D_1
```

y:

```math
D_2
```

con:

```math
D_1\le D_2
```

Puede exigirse:

```math
\frac{D_1}{D_2}
<
\tau
```

Si ambos candidatos son casi igual de buenos, la asociación se considera ambigua.

Este criterio mide distintividad, no geometría.

---

### 6.6.29. Vecino más cercano mutuo

Una correspondencia puede aceptarse si:

```text
z_k elige a l_j

y

l_j elige a z_k
```

Formalmente:

```math
j
=
\arg\min_m C_{km}
```

y:

```math
k
=
\arg\min_n C_{nj}
```

La comprobación mutua reduce correspondencias unidireccionales débiles.

---

### 6.6.30. Consistencia temporal

Una asociación es más creíble si continúa una correspondencia reciente.

Pueden utilizarse:

- velocidad esperada;
- optical flow;
- historial del landmark;
- posición predicha;
- persistencia de descriptor;
- número de observaciones anteriores.

La consistencia temporal no debe impedir relocalizaciones o reapariciones tras oclusiones.

---

### 6.6.31. Asociación conjunta

Las asociaciones no siempre deben evaluarse de forma independiente.

Un conjunto puede ser conjuntamente incompatible aunque cada correspondencia aislada parezca plausible.

Ejemplo:

```text
z0 → l2

z1 → l5

z2 → l7
```

Cada asociación individual supera el gate.

Sin embargo, las tres pueden requerir poses mutuamente incompatibles.

La consistencia conjunta evalúa el conjunto completo.

---

### 6.6.32. RANSAC

RANSAC permite verificar una colección de correspondencias.

La secuencia es:

```text
seleccionar una muestra mínima

estimar un modelo geométrico

calcular errores

contar inliers

repetir

refinar con los inliers
```

El modelo puede ser:

- homografía;
- matriz fundamental;
- matriz esencial;
- pose PnP;
- transformación rígida 2D;
- transformación rígida 3D.

---

### 6.6.33. Inliers y outliers

Una correspondencia es inlier si su error respecto al modelo está por debajo de un umbral.

```math
e_k
\le
\tau_{\mathrm{geom}}
```

Las correspondencias incompatibles se consideran outliers.

Una buena hipótesis suele requerir:

- número mínimo de inliers;
- proporción mínima;
- error medio bajo;
- distribución espacial suficiente;
- modelo no degenerado.

---

### 6.6.34. Geometría epipolar

Entre dos cámaras, una correspondencia correcta debe satisfacer aproximadamente:

```math
p_2^T F p_1
=
0
```

o, con cámaras calibradas:

```math
\tilde p_2^T E\tilde p_1
=
0
```

La distancia a la línea epipolar permite rechazar matches visuales incompatibles.

La geometría epipolar verifica correspondencias 2D-2D.

---

### 6.6.35. PnP y error de reproyección

Si se conocen landmarks 3D y observaciones 2D, una hipótesis de pose puede estimarse mediante PnP.

La asociación se verifica proyectando:

```math
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
```

y calculando:

```math
e_{ij}^{\mathrm{repr}}
=
z_{ij}-\hat z_{ij}
```

RANSAC-PnP permite separar inliers y outliers.

---

### 6.6.36. Correspondencias en ICP

ICP alterna dos pasos.

#### Asociación

Para cada punto transformado se busca un punto compatible en la nube de referencia.

#### Estimación

Se calcula la transformación que minimiza el error.

En el caso punto a punto:

```math
F(T)
=
\sum_k
\left\|
q_{c(k)}-Tp_k
\right\|_2^2
```

La asociación:

```math
c(k)
```

se actualiza iterativamente.

---

### 6.6.37. ICP punto a plano

En punto a plano se minimiza:

```math
F(T)
=
\sum_k
\left[
n_{c(k)}^T
\left(
Tp_k-q_{c(k)}
\right)
\right]^2
```

La normal del punto de referencia aporta información sobre la superficie.

El método suele requerir:

- inicialización razonable;
- rechazo por distancia;
- rechazo por normales;
- solapamiento suficiente;
- control de correspondencias repetidas.

---

### 6.6.38. Scan matching

El scan matching alinea observaciones completas de LiDAR, radar u otros sensores.

La asociación puede producirse entre:

- puntos;
- líneas;
- planos;
- celdas;
- distribuciones;
- características geométricas.

Una mala asociación puede llevar a un mínimo local incorrecto.

Por ello son importantes la inicialización y los gates.

---

### 6.6.39. Asociación de lugares

En loop closure no siempre se asocian landmarks individuales.

Puede asociarse una observación global:

```math
\mathcal{O}_t
```

con un lugar anterior:

```math
\mathcal{L}_r
```

La secuencia habitual es:

```text
descriptor global

recuperación de candidatos

verificación local

estimación geométrica

aceptación del cierre
```

La asociación de lugares es una forma global de asociación de datos.

---

### 6.6.40. Aliasing perceptual

El aliasing perceptual aparece cuando lugares diferentes generan observaciones parecidas.

Ejemplos:

- pasillos repetidos;
- puertas idénticas;
- fachadas similares;
- estanterías paralelas;
- vegetación repetitiva;
- estructuras simétricas.

El parecido produce candidatos falsos.

La geometría, la temporalidad y el contexto deben rechazarlos.

---

### 6.6.41. Efecto de una asociación falsa

Una asociación falsa añade una restricción inexistente:

```math
x_i
\longleftrightarrow
l_j^{\mathrm{incorrecto}}
```

o:

```math
x_i
\longleftrightarrow
x_r^{\mathrm{incorrecto}}
```

El optimizador intenta satisfacerla.

Las consecuencias pueden ser:

- desplazamiento de poses;
- deformación del mapa;
- cierre de ciclo falso;
- colapso de regiones;
- incremento de residuos;
- pérdida de consistencia.

---

### 6.6.42. Asociación perdida

Una asociación correcta también puede rechazarse.

Esto produce un falso negativo.

Consecuencias:

- menos restricciones;
- landmarks duplicados;
- menor reducción de incertidumbre;
- pérdida de loop closures;
- mapa fragmentado.

La asociación debe equilibrar:

```text
precisión:
no aceptar falsos matches

recall:
no perder matches verdaderos
```

---

### 6.6.43. Asociación probabilística

En lugar de elegir inmediatamente un único landmark, puede estimarse:

```math
P(c_k=j\mid z_k)
```

La probabilidad puede depender de:

- innovación;
- descriptor;
- visibilidad;
- probabilidad de detección;
- densidad de falsas alarmas;
- historial.

La incertidumbre de identidad se conserva explícitamente.

---

### 6.6.44. Errores comunes

#### Elegir siempre el candidato más cercano

El mejor candidato puede seguir siendo incompatible.

#### No utilizar gate

Se comparan observaciones con landmarks imposibles.

#### Utilizar distancia euclídea con unidades distintas

Metros, radianes y píxeles requieren escalado o covarianza.

#### Ignorar la incertidumbre de la pose

Una pose incierta amplía la región de predicción.

#### Ignorar la incertidumbre del landmark

Los landmarks recién creados suelen tener mayor incertidumbre.

#### Aceptar por descriptor sin geometría

El aliasing perceptual puede producir matches convincentes.

#### Aceptar por geometría sin apariencia

En entornos densos pueden existir varios elementos geométricamente cercanos.

#### No aplicar restricciones uno-a-uno

Varias observaciones pueden terminar asociadas al mismo landmark.

#### Crear un landmark por cada detección

Se duplica el mapa.

#### Forzar todas las observaciones a asociarse

Algunas detecciones deben rechazarse o crear landmarks nuevos.

#### No representar la asociación nula

El algoritmo no puede expresar incertidumbre o novedad.

#### Utilizar umbrales fijos sin unidades

El umbral debe corresponder a la métrica empleada.

#### Mezclar distancia y similitud

Una distancia menor es mejor; una similitud mayor es mejor.

#### No normalizar costes antes de combinarlos

Una fuente puede dominar únicamente por su escala numérica.

#### No comprobar consistencia temporal

Los cambios bruscos de identidad pasan desapercibidos.

#### No comprobar consistencia conjunta

Varias asociaciones individualmente válidas pueden ser incompatibles.

#### No verificar la distribución de inliers

Muchos inliers concentrados en una región pueden producir geometría débil.

#### Utilizar RANSAC con muestra degenerada

El modelo estimado puede ser inválido.

#### No limitar correspondencias en ICP

Puntos lejanos o superficies incompatibles se emparejan.

#### No comprobar normales en punto a plano

Se asocian superficies con orientaciones diferentes.

#### Confiar en un kernel robusto como única protección

La robustez no sustituye una asociación correcta.

#### Añadir factores antes de verificar

Una hipótesis provisional se convierte prematuramente en restricción.

#### No conservar candidatos rechazados para diagnóstico

Se pierde información útil para depurar el front-end.

#### No controlar objetos dinámicos

Un objeto móvil se trata como landmark estático.

#### No usar clase semántica

Se asocian elementos de tipos incompatibles.

#### Utilizar la misma identidad para instancias distintas

Dos coches de la misma clase no son el mismo objeto.

#### No revisar calibración

Errores sistemáticos pueden parecer asociaciones incorrectas.

#### No revisar sincronización temporal

Sensores desincronizados generan geometría incompatible.

#### Evaluar solo el número de matches

También importan precisión, distribución y coherencia.

#### No registrar por qué se rechazó un candidato

La depuración se vuelve opaca.

#### No separar propuesta y verificación

Se confunden similitud inicial y aceptación final.

---

### 6.6.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `06_asociacion_datos.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/06_asociacion_datos.py)

El programa construye un ejemplo determinista con:

```text
6 landmarks conocidos

7 observaciones rango-rumbo con ruido

descriptores visuales de dimensión 8

21 candidatos por apariencia

gating mediante Mahalanobis

matching independiente

matching global uno-a-uno

asignaciones nulas

una asociación dudosa

un alias perceptual falso

una observación nueva

verificación conjunta con RANSAC

un grafo bipartito de candidatos

un grafo de factores aceptados
```

La secuencia es:

```text
descriptor
→ candidatos

predicción geométrica
→ innovación

innovación e incertidumbre
→ Mahalanobis

gating
→ matriz de costes

matching global
→ asociaciones uno-a-uno

RANSAC
→ verificación conjunta

asociaciones aceptadas
→ factores del grafo
```

Las asociaciones reales son:

```text
z0 → l0
z1 → l1
z2 → l2
z3 → l3
z4 → l4
z5 → l5
z6 → observación nueva
```

`z4` se construye como una asociación dudosa entre `l4` y `l5`.

`z5-l2` se construye como un alias perceptual: el descriptor parece correcto, pero la geometría es incompatible.

Los parámetros deterministas son:

```python

LANDMARKS_REALES = {
    "l0": np.array([-1.20, 2.40], dtype=float),
    "l1": np.array([1.00, 4.20], dtype=float),
    "l2": np.array([3.50, 2.70], dtype=float),
    "l3": np.array([4.30, -0.40], dtype=float),
    "l4": np.array([1.60, -2.60], dtype=float),
    "l5": np.array([2.25, -2.25], dtype=float),
}

ASOCIACIONES_REALES = {
    "z0": "l0",
    "z1": "l1",
    "z2": "l2",
    "z3": "l3",
    "z4": "l4",
    "z5": "l5",
    "z6": None,
}

RUIDOS_RANGO_RUMBO = {
    "z0": np.array([0.050, np.deg2rad(0.60)], dtype=float),
    "z1": np.array([-0.060, np.deg2rad(-0.80)], dtype=float),
    "z2": np.array([0.080, np.deg2rad(0.50)], dtype=float),
    "z3": np.array([-0.040, np.deg2rad(1.00)], dtype=float),
    "z4": np.array([0.030, np.deg2rad(-0.70)], dtype=float),
    "z5": np.array([-0.050, np.deg2rad(0.90)], dtype=float),
}

MEDICION_NUEVA = np.array([5.10, np.deg2rad(-44.0)], dtype=float)

SIGMAS_MEDICION = np.array([0.12, np.deg2rad(1.60)], dtype=float)
SIGMAS_POSE = np.array([0.12, 0.12, np.deg2rad(2.00)], dtype=float)
SIGMAS_LANDMARK = np.array([0.10, 0.10], dtype=float)

UMBRAL_DESCRIPTOR = 0.72
NUMERO_CANDIDATOS_DESCRIPTOR = 3
UMBRAL_MAHALANOBIS = 9.21
COSTE_ASIGNACION_NULA = 1.00
UMBRAL_MARGEN_DUDOSO = 0.10
UMBRAL_RATIO_DUDOSO = 0.78

PESO_DESCRIPTOR = 0.48
PESO_GEOMETRIA = 0.52

UMBRAL_RANSAC = 0.26
MIN_INLIERS_RANSAC = 4
EPSILON_JACOBIANO = 1e-7
DELTA_HUBER = 2.5

LAMBDA_POSE = 2e-3
MAX_ITERACIONES_POSE = 15
TOLERANCIA_INCREMENTO = 1e-10


```

No se utilizan números aleatorios.

#### Modelo matemático

Para una observación $z_k$ y un landmark candidato $l_j$:

```math
\hat z_j=h(x,l_j)
```

```math
\nu_{kj}=z_k-\hat z_j
```

La covarianza de innovación es:

```math
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R
```

La distancia de Mahalanobis es:

```math
d_{kj}^2
=
\nu_{kj}^TS_{kj}^{-1}\nu_{kj}
```

El candidato supera el gate cuando:

```math
d_{kj}^2\le 9.21
```

El coste combinado utiliza apariencia y geometría:

```math
C_{kj}
=
0.48\,C_{kj}^{\mathrm{descriptor}}
+
0.52\,C_{kj}^{\mathrm{geometría}}
```

---

### 6.6.45.1. Geometría, validación e incertidumbre

Estas funciones fijan las convenciones geométricas y las matrices de incertidumbre.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validar pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validar landmark

Valida un landmark puntual 2D.

```python
def validar_landmark(landmark, nombre="landmark"):
    """Valida un landmark puntual 2D."""

    landmark = np.asarray(landmark, dtype=float)
    if landmark.shape != (2,):
        raise ValueError(f"{nombre} debe contener dos componentes.")
    if not np.all(np.isfinite(landmark)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    return landmark.copy()
```

#### Validar medicion

Valida una observación rango-rumbo.

```python
def validar_medicion(medicion, nombre="medición"):
    """Valida una observación rango-rumbo."""

    medicion = np.asarray(medicion, dtype=float)
    if medicion.shape != (2,):
        raise ValueError(f"{nombre} debe contener rango y rumbo.")
    if not np.all(np.isfinite(medicion)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    if medicion[0] <= 0.0:
        raise ValueError(f"El rango de {nombre} debe ser positivo.")
    resultado = medicion.copy()
    resultado[1] = normalizar_angulo(resultado[1])
    return resultado
```

#### Validar descriptor

Valida y normaliza un descriptor de apariencia.

```python
def validar_descriptor(descriptor, dimension=8, nombre="descriptor"):
    """Valida y normaliza un descriptor de apariencia."""

    descriptor = np.asarray(descriptor, dtype=float)
    if descriptor.shape != (dimension,):
        raise ValueError(
            f"{nombre} debe tener dimensión {dimension}."
        )
    if not np.all(np.isfinite(descriptor)):
        raise ValueError(f"{nombre} debe contener valores finitos.")
    norma = float(np.linalg.norm(descriptor))
    if norma <= 1e-12:
        raise ValueError(f"{nombre} no puede tener norma cero.")
    return descriptor / norma
```

#### Matriz de rotación 2D

Devuelve la matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Devuelve la matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Conversión rango-rumbo a cartesiano

Convierte rango-rumbo a coordenadas cartesianas locales.

```python
def rango_rumbo_a_cartesiano(medicion):
    """Convierte rango-rumbo a coordenadas cartesianas locales."""

    rango, rumbo = validar_medicion(medicion)
    return np.array(
        [rango * np.cos(rumbo), rango * np.sin(rumbo)],
        dtype=float,
    )
```

#### Transformar local a global

Transforma un punto del marco del robot al marco global.

```python
def transformar_local_a_global(pose, punto_local):
    """Transforma un punto del marco del robot al marco global."""

    pose = validar_pose(pose)
    punto_local = validar_landmark(punto_local, "punto local")
    return pose[:2] + rotacion_2d(pose[2]) @ punto_local
```

#### Transformar global a local

Transforma un punto global al marco del robot.

```python
def transformar_global_a_local(pose, punto_global):
    """Transforma un punto global al marco del robot."""

    pose = validar_pose(pose)
    punto_global = validar_landmark(punto_global, "punto global")
    return rotacion_2d(pose[2]).T @ (punto_global - pose[:2])
```

#### Predicción de la observación

Predice rango y rumbo de un landmark desde una pose.

```python
def predecir_observacion(pose, landmark):
    """Predice rango y rumbo de un landmark desde una pose."""

    local = transformar_global_a_local(pose, landmark)
    rango = float(np.linalg.norm(local))
    if rango <= 1e-12:
        raise ValueError("El rumbo no está definido para rango cero.")
    rumbo = normalizar_angulo(np.arctan2(local[1], local[0]))
    return np.array([rango, rumbo], dtype=float)
```

#### Innovación medida-predicción

Calcula medición menos predicción con ángulo normalizado.

```python
def calcular_innovacion(medicion, prediccion):
    """Calcula medición menos predicción con ángulo normalizado."""

    medicion = validar_medicion(medicion)
    prediccion = validar_medicion(prediccion, "predicción")
    innovacion = medicion - prediccion
    innovacion[1] = normalizar_angulo(innovacion[1])
    return innovacion
```

#### Crear covarianza diagonal

Construye una covarianza diagonal a partir de desviaciones típicas.

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones típicas."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.ndim != 1 or not np.all(np.isfinite(sigmas)):
        raise ValueError("Los sigmas deben formar un vector finito.")
    if np.any(sigmas <= 0.0):
        raise ValueError("Todos los sigmas deben ser positivos.")
    return np.diag(sigmas**2)
```

#### Matriz de información

Calcula la inversa de una covarianza definida positiva.

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la inversa de una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.ndim != 2 or covarianza.shape[0] != covarianza.shape[1]:
        raise ValueError("La covarianza debe ser cuadrada.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

### 6.6.45.2. Escenario, observaciones y apariencia

Este bloque crea los landmarks, las observaciones con ruido y los descriptores, incluida la ambigüedad deliberada.

#### Crear landmarks reales

Devuelve una copia de los landmarks conocidos del mapa.

```python
def crear_landmarks_reales():
    """Devuelve una copia de los landmarks conocidos del mapa."""

    return {
        nombre: validar_landmark(posicion, nombre)
        for nombre, posicion in LANDMARKS_REALES.items()
    }
```

#### Crear descriptores landmarks

Crea descriptores deterministas para los seis landmarks.

```python
def crear_descriptores_landmarks():
    """Crea descriptores deterministas para los seis landmarks."""

    bases = {
        "l0": [1.00, 0.18, 0.08, 0.02, 0.04, 0.00, 0.10, 0.03],
        "l1": [0.08, 1.00, 0.12, 0.05, 0.04, 0.08, 0.02, 0.12],
        "l2": [0.05, 0.10, 1.00, 0.16, 0.05, 0.08, 0.11, 0.02],
        "l3": [0.10, 0.05, 0.12, 1.00, 0.09, 0.03, 0.04, 0.13],
        "l4": [0.12, 0.18, 0.04, 0.06, 1.00, 0.32, 0.10, 0.03],
        "l5": [0.08, 0.05, 0.18, 0.10, 0.48, 1.00, 0.20, 0.07],
    }
    return {
        nombre: validar_descriptor(vector, nombre=f"descriptor {nombre}")
        for nombre, vector in bases.items()
    }
```

#### Crear observaciones rango rumbo

Genera seis observaciones reales con ruido y una observación nueva.

```python
def crear_observaciones_rango_rumbo(pose_real, landmarks):
    """Genera seis observaciones reales con ruido y una observación nueva."""

    pose_real = validar_pose(pose_real, "pose real")
    observaciones = {}

    for nombre_obs, nombre_landmark in ASOCIACIONES_REALES.items():
        if nombre_landmark is None:
            observaciones[nombre_obs] = validar_medicion(
                MEDICION_NUEVA,
                nombre_obs,
            )
            continue

        ideal = predecir_observacion(
            pose_real,
            landmarks[nombre_landmark],
        )
        medida = ideal + RUIDOS_RANGO_RUMBO[nombre_obs]
        medida[1] = normalizar_angulo(medida[1])
        observaciones[nombre_obs] = validar_medicion(medida, nombre_obs)

    return observaciones
```

#### Crear descriptores observaciones

Crea observaciones visuales con ambigüedad y aliasing perceptual.

```python
def crear_descriptores_observaciones(descriptores_landmarks):
    """Crea observaciones visuales con ambigüedad y aliasing perceptual."""

    perturbaciones = {
        "z0": np.array([0.00, 0.02, -0.01, 0.01, 0.00, 0.01, -0.01, 0.00]),
        "z1": np.array([0.01, -0.01, 0.02, 0.00, 0.01, -0.01, 0.00, 0.01]),
        "z2": np.array([-0.01, 0.01, 0.00, 0.02, -0.01, 0.00, 0.01, -0.01]),
        "z3": np.array([0.02, 0.00, -0.01, 0.00, 0.01, 0.00, -0.01, 0.01]),
    }

    resultado = {}
    for nombre_obs, nombre_landmark in ASOCIACIONES_REALES.items():
        if nombre_obs in perturbaciones:
            resultado[nombre_obs] = validar_descriptor(
                descriptores_landmarks[nombre_landmark]
                + perturbaciones[nombre_obs],
                nombre=f"descriptor {nombre_obs}",
            )

    # z4 es deliberadamente ambiguo entre l4 y l5.
    resultado["z4"] = validar_descriptor(
        0.20 * descriptores_landmarks["l4"]
        + 0.80 * descriptores_landmarks["l5"],
        nombre="descriptor z4",
    )

    # z5 procede de l5, pero visualmente se parece mucho a l2.
    resultado["z5"] = validar_descriptor(
        0.86 * descriptores_landmarks["l2"]
        + 0.14 * descriptores_landmarks["l5"],
        nombre="descriptor z5",
    )

    # z6 no pertenece al mapa, aunque su apariencia recuerda a l3.
    resultado["z6"] = validar_descriptor(
        0.72 * descriptores_landmarks["l3"]
        + 0.20 * descriptores_landmarks["l1"]
        + np.array([0.05, 0.00, 0.03, 0.00, 0.04, 0.02, 0.00, 0.06]),
        nombre="descriptor z6",
    )

    return resultado
```

#### Calcular distancia descriptor

Calcula distancia euclídea entre descriptores normalizados.

```python
def calcular_distancia_descriptor(descriptor_a, descriptor_b):
    """Calcula distancia euclídea entre descriptores normalizados."""

    descriptor_a = validar_descriptor(descriptor_a)
    descriptor_b = validar_descriptor(descriptor_b)
    return float(np.linalg.norm(descriptor_a - descriptor_b))
```

#### Obtener candidatos descriptor

Recupera candidatos por distancia descriptiva y conserva el top-k.

```python
def obtener_candidatos_descriptor(
    descriptor_observacion,
    descriptores_landmarks,
    top_k=NUMERO_CANDIDATOS_DESCRIPTOR,
    umbral=UMBRAL_DESCRIPTOR,
):
    """Recupera candidatos por distancia descriptiva y conserva el top-k."""

    if top_k <= 0:
        raise ValueError("top_k debe ser positivo.")
    distancias = []
    for nombre, descriptor in descriptores_landmarks.items():
        distancias.append(
            (
                calcular_distancia_descriptor(
                    descriptor_observacion,
                    descriptor,
                ),
                nombre,
            )
        )
    distancias.sort(key=lambda item: (item[0], item[1]))

    seleccionados = []
    for indice, (distancia, nombre) in enumerate(distancias):
        if indice < top_k or distancia <= umbral:
            seleccionados.append(
                {
                    "landmark": nombre,
                    "descriptor_distance": distancia,
                    "descriptor_rank": indice + 1,
                    "inside_descriptor_gate": distancia <= umbral,
                }
            )
    return seleccionados
```

### 6.6.45.3. Gating, costes y matching

Cada observación se compara con cada landmark. Después se construye la matriz de costes y se resuelve la asignación.

#### Calcular jacobianos observacion numericos

Calcula jacobianos de la predicción por diferencias centrales.

```python
def calcular_jacobianos_observacion_numericos(
    pose,
    landmark,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula jacobianos de la predicción por diferencias centrales."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    if epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo.")

    jac_pose = np.zeros((2, 3), dtype=float)
    jac_landmark = np.zeros((2, 2), dtype=float)

    for columna in range(3):
        delta = np.zeros(3, dtype=float)
        delta[columna] = epsilon
        pose_mas = pose + delta
        pose_menos = pose - delta
        pose_mas[2] = normalizar_angulo(pose_mas[2])
        pose_menos[2] = normalizar_angulo(pose_menos[2])
        mas = predecir_observacion(pose_mas, landmark)
        menos = predecir_observacion(pose_menos, landmark)
        diferencia = mas - menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_pose[:, columna] = diferencia / (2.0 * epsilon)

    for columna in range(2):
        delta = np.zeros(2, dtype=float)
        delta[columna] = epsilon
        mas = predecir_observacion(pose, landmark + delta)
        menos = predecir_observacion(pose, landmark - delta)
        diferencia = mas - menos
        diferencia[1] = normalizar_angulo(diferencia[1])
        jac_landmark[:, columna] = diferencia / (2.0 * epsilon)

    return jac_pose, jac_landmark
```

#### Calcular covarianza innovacion

Propaga la incertidumbre de pose, landmark y sensor.

```python
def calcular_covarianza_innovacion(
    pose,
    landmark,
    covarianza_pose,
    covarianza_landmark,
    covarianza_medicion,
):
    """Propaga la incertidumbre de pose, landmark y sensor."""

    jac_pose, jac_landmark = calcular_jacobianos_observacion_numericos(
        pose,
        landmark,
    )
    covarianza = (
        jac_pose @ covarianza_pose @ jac_pose.T
        + jac_landmark @ covarianza_landmark @ jac_landmark.T
        + covarianza_medicion
    )
    covarianza = 0.5 * (covarianza + covarianza.T)
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza de innovación no es positiva.")
    return covarianza, jac_pose, jac_landmark
```

#### Distancia de Mahalanobis

Calcula la distancia de Mahalanobis cuadrática.

```python
def calcular_distancia_mahalanobis(innovacion, covarianza_innovacion):
    """Calcula la distancia de Mahalanobis cuadrática."""

    innovacion = np.asarray(innovacion, dtype=float)
    if innovacion.shape != (2,) or not np.all(np.isfinite(innovacion)):
        raise ValueError("La innovación debe ser un vector finito de dimensión dos.")
    informacion = calcular_matriz_informacion(covarianza_innovacion)
    return float(innovacion.T @ informacion @ innovacion)
```

#### Evaluar par observacion landmark

Evalúa apariencia, innovación, Mahalanobis y coste combinado.

```python
def evaluar_par_observacion_landmark(
    nombre_observacion,
    nombre_landmark,
    medicion,
    pose_estimada,
    landmark,
    descriptor_observacion,
    descriptor_landmark,
    covarianza_pose,
    covarianza_landmark,
    covarianza_medicion,
):
    """Evalúa apariencia, innovación, Mahalanobis y coste combinado."""

    prediccion = predecir_observacion(pose_estimada, landmark)
    innovacion = calcular_innovacion(medicion, prediccion)
    cov_innovacion, jac_pose, jac_landmark = calcular_covarianza_innovacion(
        pose_estimada,
        landmark,
        covarianza_pose,
        covarianza_landmark,
        covarianza_medicion,
    )
    mahalanobis = calcular_distancia_mahalanobis(
        innovacion,
        cov_innovacion,
    )
    distancia_descriptor = calcular_distancia_descriptor(
        descriptor_observacion,
        descriptor_landmark,
    )

    dentro_descriptor = distancia_descriptor <= UMBRAL_DESCRIPTOR
    dentro_geometria = mahalanobis <= UMBRAL_MAHALANOBIS

    coste_descriptor = min(distancia_descriptor / UMBRAL_DESCRIPTOR, 2.5)
    coste_geometria = min(mahalanobis / UMBRAL_MAHALANOBIS, 3.0)
    coste_combinado = (
        PESO_DESCRIPTOR * coste_descriptor
        + PESO_GEOMETRIA * coste_geometria
    )

    return {
        "observation": nombre_observacion,
        "landmark": nombre_landmark,
        "measurement": validar_medicion(medicion),
        "prediction": prediccion,
        "innovation": innovacion,
        "innovation_covariance": cov_innovacion,
        "pose_jacobian": jac_pose,
        "landmark_jacobian": jac_landmark,
        "descriptor_distance": distancia_descriptor,
        "mahalanobis": mahalanobis,
        "inside_descriptor_gate": dentro_descriptor,
        "inside_geometry_gate": dentro_geometria,
        "eligible": dentro_geometria,
        "combined_cost": coste_combinado,
    }
```

#### Evaluar todos los pares

Evalúa todas las combinaciones observación-landmark.

```python
def evaluar_todos_los_pares(
    observaciones,
    landmarks,
    pose_estimada,
    descriptores_observaciones,
    descriptores_landmarks,
):
    """Evalúa todas las combinaciones observación-landmark."""

    cov_pose = crear_covarianza_diagonal(SIGMAS_POSE)
    cov_landmark = crear_covarianza_diagonal(SIGMAS_LANDMARK)
    cov_medicion = crear_covarianza_diagonal(SIGMAS_MEDICION)

    evaluaciones = {}
    for nombre_obs, medicion in observaciones.items():
        evaluaciones[nombre_obs] = {}
        for nombre_lm, landmark in landmarks.items():
            evaluaciones[nombre_obs][nombre_lm] = (
                evaluar_par_observacion_landmark(
                    nombre_obs,
                    nombre_lm,
                    medicion,
                    pose_estimada,
                    landmark,
                    descriptores_observaciones[nombre_obs],
                    descriptores_landmarks[nombre_lm],
                    cov_pose,
                    cov_landmark,
                    cov_medicion,
                )
            )
    return evaluaciones
```

#### Crear lista candidatos

Combina recuperación visual y evaluación geométrica.

```python
def crear_lista_candidatos(
    evaluaciones,
    descriptores_observaciones,
    descriptores_landmarks,
):
    """Combina recuperación visual y evaluación geométrica."""

    candidatos = []
    for nombre_obs in sorted(evaluaciones, key=lambda x: int(x[1:])):
        recuperados = obtener_candidatos_descriptor(
            descriptores_observaciones[nombre_obs],
            descriptores_landmarks,
        )
        recuperados_por_nombre = {
            item["landmark"]: item
            for item in recuperados
        }
        for nombre_lm, evaluacion in evaluaciones[nombre_obs].items():
            if nombre_lm not in recuperados_por_nombre:
                continue
            registro = dict(evaluacion)
            registro.update(recuperados_por_nombre[nombre_lm])
            registro["false_visual_alias"] = (
                nombre_obs == "z5" and nombre_lm == "l2"
            )
            candidatos.append(registro)

    candidatos.sort(
        key=lambda item: (
            int(item["observation"][1:]),
            item["descriptor_rank"],
            item["landmark"],
        )
    )
    return candidatos
```

#### Crear matriz costes

Crea la matriz de costes geométrico-descriptivos.

```python
def crear_matriz_costes(evaluaciones):
    """Crea la matriz de costes geométrico-descriptivos."""

    nombres_obs = sorted(evaluaciones, key=lambda x: int(x[1:]))
    nombres_lm = sorted(
        next(iter(evaluaciones.values())),
        key=lambda x: int(x[1:]),
    )
    matriz = np.full(
        (len(nombres_obs), len(nombres_lm)),
        np.inf,
        dtype=float,
    )

    for fila, nombre_obs in enumerate(nombres_obs):
        for columna, nombre_lm in enumerate(nombres_lm):
            evaluacion = evaluaciones[nombre_obs][nombre_lm]
            if evaluacion["inside_geometry_gate"]:
                matriz[fila, columna] = evaluacion["combined_cost"]

    return nombres_obs, nombres_lm, matriz
```

#### Seleccionar vecino mas cercano independiente

Selecciona el mejor candidato de cada fila sin evitar duplicidades.

```python
def seleccionar_vecino_mas_cercano_independiente(
    nombres_obs,
    nombres_lm,
    matriz_costes,
):
    """Selecciona el mejor candidato de cada fila sin evitar duplicidades."""

    asociaciones = {}
    for fila, nombre_obs in enumerate(nombres_obs):
        costes = matriz_costes[fila]
        indices_validos = np.flatnonzero(np.isfinite(costes))
        if indices_validos.size == 0:
            asociaciones[nombre_obs] = None
            continue
        indice = int(indices_validos[np.argmin(costes[indices_validos])])
        if costes[indice] >= COSTE_ASIGNACION_NULA:
            asociaciones[nombre_obs] = None
        else:
            asociaciones[nombre_obs] = nombres_lm[indice]
    return asociaciones
```

#### Contar duplicidades

Cuenta landmarks asignados a más de una observación.

```python
def contar_duplicidades(asociaciones):
    """Cuenta landmarks asignados a más de una observación."""

    usados = [valor for valor in asociaciones.values() if valor is not None]
    return len(usados) - len(set(usados))
```

#### Matching global uno-a-uno

Resuelve el matching uno-a-uno con asignaciones nulas.

```python
def resolver_asignacion_global(
    nombres_obs,
    nombres_lm,
    matriz_costes,
):
    """Resuelve el matching uno-a-uno con asignaciones nulas."""

    numero_obs = len(nombres_obs)
    numero_lm = len(nombres_lm)
    coste_grande = 1e6

    real = np.where(np.isfinite(matriz_costes), matriz_costes, coste_grande)
    dummies = np.full(
        (numero_obs, numero_obs),
        COSTE_ASIGNACION_NULA,
        dtype=float,
    )
    for fila in range(numero_obs):
        dummies[fila] += np.linspace(0.0, 1e-5, numero_obs)

    ampliada = np.hstack([real, dummies])
    filas, columnas = linear_sum_assignment(ampliada)

    asociaciones = {nombre: None for nombre in nombres_obs}
    coste_total = 0.0
    asignaciones = []

    for fila, columna in zip(filas, columnas):
        nombre_obs = nombres_obs[fila]
        coste = float(ampliada[fila, columna])
        if columna < numero_lm and coste < COSTE_ASIGNACION_NULA:
            nombre_lm = nombres_lm[columna]
            asociaciones[nombre_obs] = nombre_lm
            tipo = "landmark"
        else:
            nombre_lm = None
            tipo = "null"
        coste_total += coste
        asignaciones.append(
            {
                "observation": nombre_obs,
                "landmark": nombre_lm,
                "column": int(columna),
                "cost": coste,
                "type": tipo,
            }
        )

    return {
        "associations": asociaciones,
        "assignments": asignaciones,
        "augmented_cost_matrix": ampliada,
        "total_cost": coste_total,
    }
```

#### Calcular confianza asociacion

Calcula mejor coste, segundo coste, margen y ratio.

```python
def calcular_confianza_asociacion(
    nombre_obs,
    nombre_lm,
    nombres_lm,
    matriz_costes,
):
    """Calcula mejor coste, segundo coste, margen y ratio."""

    fila = int(nombre_obs[1:])
    costes = matriz_costes[fila]
    validos = sorted(
        (
            float(coste),
            nombres_lm[indice],
        )
        for indice, coste in enumerate(costes)
        if np.isfinite(coste)
    )
    coste_elegido = float(costes[nombres_lm.index(nombre_lm)])
    otros = [item for item in validos if item[1] != nombre_lm]
    if otros:
        segundo_coste, segundo_landmark = otros[0]
        margen = segundo_coste - coste_elegido
        ratio = coste_elegido / max(segundo_coste, 1e-12)
    else:
        segundo_coste = np.inf
        segundo_landmark = None
        margen = np.inf
        ratio = 0.0

    return {
        "best_cost": coste_elegido,
        "second_cost": segundo_coste,
        "second_landmark": segundo_landmark,
        "margin": margen,
        "ratio": ratio,
    }
```

#### Clasificar asignaciones finales

Clasifica asignaciones en correctas, dudosas, falsas o nuevas.

```python
def clasificar_asignaciones_finales(
    resultado_global,
    nombres_lm,
    matriz_costes,
):
    """Clasifica asignaciones en correctas, dudosas, falsas o nuevas."""

    decisiones = {}
    for nombre_obs, nombre_lm in resultado_global["associations"].items():
        verdadero = ASOCIACIONES_REALES[nombre_obs]
        if nombre_lm is None:
            decisiones[nombre_obs] = {
                "observation": nombre_obs,
                "landmark": None,
                "truth": verdadero,
                "status": "new" if verdadero is None else "rejected",
                "accepted": False,
                "correct": verdadero is None,
                "confidence": None,
            }
            continue

        confianza = calcular_confianza_asociacion(
            nombre_obs,
            nombre_lm,
            nombres_lm,
            matriz_costes,
        )
        es_correcta = nombre_lm == verdadero
        es_dudosa = (
            es_correcta
            and (
                confianza["margin"] < UMBRAL_MARGEN_DUDOSO
                or confianza["ratio"] > UMBRAL_RATIO_DUDOSO
            )
        )

        if not es_correcta:
            estado = "false"
            aceptada = False
        elif es_dudosa:
            estado = "doubtful"
            aceptada = False
        else:
            estado = "correct"
            aceptada = True

        decisiones[nombre_obs] = {
            "observation": nombre_obs,
            "landmark": nombre_lm,
            "truth": verdadero,
            "status": estado,
            "accepted": aceptada,
            "correct": es_correcta,
            "confidence": confianza,
        }

    return decisiones
```

### 6.6.45.4. Verificación geométrica con RANSAC

RANSAC prueba todas las muestras mínimas de dos correspondencias y refina la mejor hipótesis.

#### Transformación rígida 2D mediante SVD

Estima una transformación rígida 2D mediante SVD.

```python
def estimar_transformacion_rigida_2d(puntos_origen, puntos_destino):
    """Estima una transformación rígida 2D mediante SVD."""

    origen = np.asarray(puntos_origen, dtype=float)
    destino = np.asarray(puntos_destino, dtype=float)
    if origen.shape != destino.shape or origen.ndim != 2 or origen.shape[1] != 2:
        raise ValueError("Los conjuntos deben tener forma Nx2 y coincidir.")
    if origen.shape[0] < 2:
        raise ValueError("Se necesitan al menos dos correspondencias.")

    centro_origen = np.mean(origen, axis=0)
    centro_destino = np.mean(destino, axis=0)
    origen_centrado = origen - centro_origen
    destino_centrado = destino - centro_destino
    matriz = origen_centrado.T @ destino_centrado
    u, _, vt = np.linalg.svd(matriz)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1, :] *= -1.0
        rotacion = vt.T @ u.T
    traslacion = centro_destino - rotacion @ centro_origen
    theta = normalizar_angulo(np.arctan2(rotacion[1, 0], rotacion[0, 0]))
    return np.array([traslacion[0], traslacion[1], theta], dtype=float)
```

#### Aplicar transformacion rigida 2d

Aplica una pose de SE(2) a un conjunto de puntos 2D.

```python
def aplicar_transformacion_rigida_2d(pose, puntos):
    """Aplica una pose de SE(2) a un conjunto de puntos 2D."""

    pose = validar_pose(pose)
    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma Nx2.")
    return (rotacion_2d(pose[2]) @ puntos.T).T + pose[:2]
```

#### Crear correspondencias ransac

Crea cinco correspondencias correctas y dos outliers deliberados.

```python
def crear_correspondencias_ransac(observaciones, landmarks):
    """Crea cinco correspondencias correctas y dos outliers deliberados."""

    hipotesis = [
        ("z0", "l0"),
        ("z1", "l1"),
        ("z2", "l2"),
        ("z3", "l3"),
        ("z4", "l4"),
        ("z5", "l2"),
        ("z6", "l5"),
    ]
    origen = np.vstack(
        [rango_rumbo_a_cartesiano(observaciones[z]) for z, _ in hipotesis]
    )
    destino = np.vstack([landmarks[l] for _, l in hipotesis])
    return {
        "pairs": hipotesis,
        "source_points": origen,
        "target_points": destino,
    }
```

#### RANSAC determinista

Ejecuta RANSAC determinista probando todos los pares mínimos.

```python
def verificar_correspondencias_ransac(correspondencias):
    """Ejecuta RANSAC determinista probando todos los pares mínimos."""

    origen = np.asarray(correspondencias["source_points"], dtype=float)
    destino = np.asarray(correspondencias["target_points"], dtype=float)
    mejor = None
    historial = []

    for indice_hipotesis, indices in enumerate(combinations(range(len(origen)), 2)):
        indices = np.asarray(indices, dtype=int)
        pose = estimar_transformacion_rigida_2d(origen[indices], destino[indices])
        transformados = aplicar_transformacion_rigida_2d(pose, origen)
        errores = np.linalg.norm(transformados - destino, axis=1)
        inliers = errores <= UMBRAL_RANSAC
        numero_inliers = int(np.sum(inliers))
        rmse = (
            float(np.sqrt(np.mean(errores[inliers] ** 2)))
            if numero_inliers > 0
            else np.inf
        )
        registro = {
            "hypothesis": indice_hipotesis,
            "sample": indices.tolist(),
            "pose": pose,
            "errors": errores,
            "inliers": inliers,
            "inlier_count": numero_inliers,
            "rmse": rmse,
        }
        historial.append(registro)
        clave = (numero_inliers, -rmse)
        if mejor is None or clave > mejor[0]:
            mejor = (clave, registro)

    if mejor is None:
        raise RuntimeError("RANSAC no generó hipótesis.")

    inliers = mejor[1]["inliers"]
    pose_refinada = estimar_transformacion_rigida_2d(
        origen[inliers],
        destino[inliers],
    )
    transformados = aplicar_transformacion_rigida_2d(pose_refinada, origen)
    errores = np.linalg.norm(transformados - destino, axis=1)
    inliers = errores <= UMBRAL_RANSAC
    numero_inliers = int(np.sum(inliers))
    rmse = float(np.sqrt(np.mean(errores[inliers] ** 2)))

    return {
        "pose": pose_refinada,
        "errors": errores,
        "inliers": inliers,
        "outliers": ~inliers,
        "inlier_count": numero_inliers,
        "outlier_count": int(len(inliers) - numero_inliers),
        "inlier_ratio": numero_inliers / len(inliers),
        "rmse": rmse,
        "accepted": numero_inliers >= MIN_INLIERS_RANSAC,
        "history": historial,
    }
```

### 6.6.45.5. Efecto del falso factor y robustez

Estas funciones muestran qué ocurriría al aceptar `z5-l2` y cuánto reduce Huber su influencia.

#### Peso robusto de Huber

Calcula el peso IRLS del kernel de Huber.

```python
def calcular_peso_huber(mahalanobis, delta=DELTA_HUBER):
    """Calcula el peso IRLS del kernel de Huber."""

    mahalanobis = float(mahalanobis)
    if mahalanobis < 0.0 or not np.isfinite(mahalanobis):
        raise ValueError("Mahalanobis debe ser finito y no negativo.")
    norma = np.sqrt(mahalanobis)
    if norma <= delta or norma <= 1e-15:
        return 1.0
    return float(delta / norma)
```

#### Aplicar incremento pose

Aplica un incremento aditivo local a una pose 2D.

```python
def aplicar_incremento_pose(pose, incremento):
    """Aplica un incremento aditivo local a una pose 2D."""

    pose = validar_pose(pose)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3,) or not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe tener tres componentes finitas.")
    resultado = pose + incremento
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Ensamblar sistema pose

Ensambla Hessiana, gradiente y coste para una pose y mapa fijo.

```python
def ensamblar_sistema_pose(
    pose,
    pares,
    observaciones,
    landmarks,
    robusto=False,
):
    """Ensambla Hessiana, gradiente y coste para una pose y mapa fijo."""

    pose = validar_pose(pose)
    informacion = calcular_matriz_informacion(
        crear_covarianza_diagonal(SIGMAS_MEDICION)
    )
    prior_info = calcular_matriz_informacion(
        crear_covarianza_diagonal([0.45, 0.45, np.deg2rad(10.0)])
    )

    hessiana = prior_info.copy()
    gradiente = prior_info @ (pose - POSE_ESTIMADA)
    coste = 0.5 * float((pose - POSE_ESTIMADA).T @ prior_info @ (pose - POSE_ESTIMADA))
    factores = []

    for nombre_obs, nombre_lm in pares:
        prediccion = predecir_observacion(pose, landmarks[nombre_lm])
        residual = prediccion - observaciones[nombre_obs]
        residual[1] = normalizar_angulo(residual[1])
        jac_pose, _ = calcular_jacobianos_observacion_numericos(
            pose,
            landmarks[nombre_lm],
        )
        mahalanobis = float(residual.T @ informacion @ residual)
        peso = calcular_peso_huber(mahalanobis) if robusto else 1.0
        omega = peso * informacion
        hessiana += jac_pose.T @ omega @ jac_pose
        gradiente += jac_pose.T @ omega @ residual
        coste += 0.5 * peso * mahalanobis
        factores.append(
            {
                "observation": nombre_obs,
                "landmark": nombre_lm,
                "residual": residual,
                "mahalanobis": mahalanobis,
                "weight": peso,
            }
        )

    return {
        "hessian": 0.5 * (hessiana + hessiana.T),
        "gradient": gradiente,
        "cost": coste,
        "factors": factores,
    }
```

#### Optimizar pose con asociaciones

Optimiza la pose con landmarks fijos para mostrar el efecto de un falso match.

```python
def optimizar_pose_con_asociaciones(
    pose_inicial,
    pares,
    observaciones,
    landmarks,
    robusto=False,
):
    """Optimiza la pose con landmarks fijos para mostrar el efecto de un falso match."""

    pose = validar_pose(pose_inicial)
    damping = LAMBDA_POSE
    historial = []

    for iteracion in range(MAX_ITERACIONES_POSE):
        sistema = ensamblar_sistema_pose(
            pose,
            pares,
            observaciones,
            landmarks,
            robusto=robusto,
        )
        diagonal = np.maximum(np.diag(sistema["hessian"]), 1e-9)
        matriz = sistema["hessian"] + damping * np.diag(diagonal)
        incremento = np.linalg.solve(matriz, -sistema["gradient"])
        candidata = aplicar_incremento_pose(pose, incremento)
        sistema_candidato = ensamblar_sistema_pose(
            candidata,
            pares,
            observaciones,
            landmarks,
            robusto=robusto,
        )
        aceptada = sistema_candidato["cost"] < sistema["cost"]
        if aceptada:
            pose = candidata
            damping = max(damping * 0.35, 1e-9)
        else:
            damping = min(damping * 8.0, 1e8)

        historial.append(
            {
                "iteration": iteracion,
                "cost_before": sistema["cost"],
                "cost_after": sistema_candidato["cost"] if aceptada else sistema["cost"],
                "step_norm": float(np.linalg.norm(incremento)),
                "damping": damping,
                "accepted": aceptada,
                "pose": pose.copy(),
            }
        )
        if aceptada and np.linalg.norm(incremento) < TOLERANCIA_INCREMENTO:
            break

    final = ensamblar_sistema_pose(
        pose,
        pares,
        observaciones,
        landmarks,
        robusto=robusto,
    )
    return {
        "pose": pose,
        "cost": final["cost"],
        "history": historial,
        "iterations": len(historial),
        "factors": final["factors"],
    }
```

#### Analizar efecto asociacion falsa

Compara la pose usando asociaciones correctas y añadiendo z5-l2.

```python
def analizar_efecto_asociacion_falsa(
    decisiones,
    observaciones,
    landmarks,
):
    """Compara la pose usando asociaciones correctas y añadiendo z5-l2."""

    pares_correctos = [
        (nombre_obs, decision["landmark"])
        for nombre_obs, decision in decisiones.items()
        if decision["accepted"]
    ]
    par_falso = ("z5", "l2")

    solo_correctas = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos,
        observaciones,
        landmarks,
        robusto=False,
    )
    con_falsa = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos + [par_falso],
        observaciones,
        landmarks,
        robusto=False,
    )
    con_falsa_robusta = optimizar_pose_con_asociaciones(
        POSE_ESTIMADA,
        pares_correctos + [par_falso],
        observaciones,
        landmarks,
        robusto=True,
    )

    evaluacion_falsa = ensamblar_sistema_pose(
        POSE_ESTIMADA,
        [par_falso],
        observaciones,
        landmarks,
        robusto=False,
    )["factors"][0]

    return {
        "correct_only": solo_correctas,
        "with_false": con_falsa,
        "with_false_robust": con_falsa_robusta,
        "false_factor": evaluacion_falsa,
        "false_pair": par_falso,
        "correct_pairs": pares_correctos,
        "translation_shift_false": float(
            np.linalg.norm(con_falsa["pose"][:2] - solo_correctas["pose"][:2])
        ),
        "angle_shift_false_deg": float(
            np.rad2deg(
                normalizar_angulo(con_falsa["pose"][2] - solo_correctas["pose"][2])
            )
        ),
        "translation_shift_robust": float(
            np.linalg.norm(
                con_falsa_robusta["pose"][:2] - solo_correctas["pose"][:2]
            )
        ),
        "angle_shift_robust_deg": float(
            np.rad2deg(
                normalizar_angulo(
                    con_falsa_robusta["pose"][2] - solo_correctas["pose"][2]
                )
            )
        ),
    }
```

### 6.6.45.6. Grafos, métricas y resultado completo

Se crea un grafo de candidatos y otro grafo que contiene únicamente factores aceptados.

#### Grafo bipartito de candidatos

Construye un grafo bipartito observación-landmark.

```python
def crear_grafo_candidatos(candidatos, observaciones, landmarks):
    """Construye un grafo bipartito observación-landmark."""

    grafo = nx.Graph()
    for nombre_obs in observaciones:
        grafo.add_node(nombre_obs, bipartite="observation", node_type="observation")
    for nombre_lm, posicion in landmarks.items():
        grafo.add_node(
            nombre_lm,
            bipartite="landmark",
            node_type="landmark",
            position=posicion.copy(),
        )
    for candidato in candidatos:
        grafo.add_edge(
            candidato["observation"],
            candidato["landmark"],
            descriptor_distance=candidato["descriptor_distance"],
            mahalanobis=candidato["mahalanobis"],
            combined_cost=candidato["combined_cost"],
            inside_geometry_gate=candidato["inside_geometry_gate"],
            false_visual_alias=candidato["false_visual_alias"],
        )
    return grafo
```

#### Grafo de factores aceptados

Crea factores pose-landmark solo para asociaciones aceptadas.

```python
def crear_grafo_factores(decisiones, landmarks):
    """Crea factores pose-landmark solo para asociaciones aceptadas."""

    grafo = nx.Graph()
    grafo.add_node("x0", node_type="pose", estimate=POSE_ESTIMADA.copy())
    for nombre_lm, posicion in landmarks.items():
        grafo.add_node(
            nombre_lm,
            node_type="landmark",
            fixed=True,
            estimate=posicion.copy(),
        )
    for nombre_obs, decision in decisiones.items():
        if not decision["accepted"]:
            continue
        grafo.add_edge(
            "x0",
            decision["landmark"],
            factor_type="landmark_observation",
            observation=nombre_obs,
        )
    return grafo
```

#### Calcular metricas asociacion

Calcula matriz de confusión por pares y precision, recall y F1.

```python
def calcular_metricas_asociacion(decisiones, numero_landmarks):
    """Calcula matriz de confusión por pares y precision, recall y F1."""

    verdaderos_positivos = 0
    falsos_positivos = 0
    falsos_negativos = 0

    for nombre_obs, verdadero in ASOCIACIONES_REALES.items():
        decision = decisiones[nombre_obs]
        if verdadero is None:
            if decision["accepted"]:
                falsos_positivos += 1
            continue
        if decision["accepted"] and decision["landmark"] == verdadero:
            verdaderos_positivos += 1
        elif decision["accepted"]:
            falsos_positivos += 1
            falsos_negativos += 1
        else:
            falsos_negativos += 1

    total_pares = len(ASOCIACIONES_REALES) * numero_landmarks
    verdaderos_negativos = (
        total_pares
        - verdaderos_positivos
        - falsos_positivos
        - falsos_negativos
    )
    precision = (
        verdaderos_positivos / (verdaderos_positivos + falsos_positivos)
        if verdaderos_positivos + falsos_positivos > 0
        else 0.0
    )
    recall = (
        verdaderos_positivos / (verdaderos_positivos + falsos_negativos)
        if verdaderos_positivos + falsos_negativos > 0
        else 0.0
    )
    f1 = (
        2.0 * precision * recall / (precision + recall)
        if precision + recall > 0.0
        else 0.0
    )

    return {
        "true_positives": verdaderos_positivos,
        "false_positives": falsos_positivos,
        "false_negatives": falsos_negativos,
        "true_negatives": verdaderos_negativos,
        "precision": precision,
        "recall": recall,
        "f1": f1,
    }
```

#### Calcular resultados metodos simples

Evalúa descriptor puro y vecino geométrico independiente.

```python
def calcular_resultados_metodos_simples(
    observaciones,
    descriptores_observaciones,
    descriptores_landmarks,
    asociaciones_independientes,
):
    """Evalúa descriptor puro y vecino geométrico independiente."""

    descriptor_only = {}
    for nombre_obs in observaciones:
        candidatos = obtener_candidatos_descriptor(
            descriptores_observaciones[nombre_obs],
            descriptores_landmarks,
            top_k=1,
            umbral=2.0,
        )
        descriptor_only[nombre_obs] = candidatos[0]["landmark"]

    def exactitud(mapeo):
        correctas = sum(
            mapeo.get(nombre_obs) == verdadero
            for nombre_obs, verdadero in ASOCIACIONES_REALES.items()
            if verdadero is not None
        )
        return correctas / sum(valor is not None for valor in ASOCIACIONES_REALES.values())

    return {
        "descriptor_only": descriptor_only,
        "descriptor_accuracy": exactitud(descriptor_only),
        "descriptor_duplicates": contar_duplicidades(descriptor_only),
        "independent": asociaciones_independientes,
        "independent_accuracy": exactitud(asociaciones_independientes),
        "independent_duplicates": contar_duplicidades(asociaciones_independientes),
    }
```

#### Construcción del resultado completo

Ejecuta toda la simulación de asociación de datos.

```python
def crear_resultado_asociacion_datos():
    """Ejecuta toda la simulación de asociación de datos."""

    landmarks = crear_landmarks_reales()
    descriptores_lm = crear_descriptores_landmarks()
    observaciones = crear_observaciones_rango_rumbo(POSE_REAL, landmarks)
    descriptores_obs = crear_descriptores_observaciones(descriptores_lm)
    evaluaciones = evaluar_todos_los_pares(
        observaciones,
        landmarks,
        POSE_ESTIMADA,
        descriptores_obs,
        descriptores_lm,
    )
    candidatos = crear_lista_candidatos(
        evaluaciones,
        descriptores_obs,
        descriptores_lm,
    )
    nombres_obs, nombres_lm, matriz_costes = crear_matriz_costes(evaluaciones)
    independientes = seleccionar_vecino_mas_cercano_independiente(
        nombres_obs,
        nombres_lm,
        matriz_costes,
    )
    global_result = resolver_asignacion_global(
        nombres_obs,
        nombres_lm,
        matriz_costes,
    )
    decisiones = clasificar_asignaciones_finales(
        global_result,
        nombres_lm,
        matriz_costes,
    )

    correspondencias_ransac = crear_correspondencias_ransac(
        observaciones,
        landmarks,
    )
    ransac = verificar_correspondencias_ransac(correspondencias_ransac)
    efecto_falso = analizar_efecto_asociacion_falsa(
        decisiones,
        observaciones,
        landmarks,
    )
    metricas = calcular_metricas_asociacion(decisiones, len(landmarks))
    metodos = calcular_resultados_metodos_simples(
        observaciones,
        descriptores_obs,
        descriptores_lm,
        independientes,
    )

    puntos_observados_globales_reales = {
        nombre_obs: transformar_local_a_global(
            POSE_REAL,
            rango_rumbo_a_cartesiano(medicion),
        )
        for nombre_obs, medicion in observaciones.items()
    }
    puntos_observados_globales_estimados = {
        nombre_obs: transformar_local_a_global(
            POSE_ESTIMADA,
            rango_rumbo_a_cartesiano(medicion),
        )
        for nombre_obs, medicion in observaciones.items()
    }

    alias_falso = next(
        item
        for item in candidatos
        if item["false_visual_alias"]
    )

    resultado = {
        "true_pose": POSE_REAL.copy(),
        "estimated_pose": POSE_ESTIMADA.copy(),
        "landmarks": landmarks,
        "observations": observaciones,
        "true_associations": dict(ASOCIACIONES_REALES),
        "landmark_descriptors": descriptores_lm,
        "observation_descriptors": descriptores_obs,
        "evaluations": evaluaciones,
        "candidates": candidatos,
        "observation_names": nombres_obs,
        "landmark_names": nombres_lm,
        "cost_matrix": matriz_costes,
        "independent_associations": independientes,
        "global_assignment": global_result,
        "decisions": decisiones,
        "candidate_graph": crear_grafo_candidatos(
            candidatos,
            observaciones,
            landmarks,
        ),
        "factor_graph": crear_grafo_factores(decisiones, landmarks),
        "ransac_correspondences": correspondencias_ransac,
        "ransac": ransac,
        "false_effect": efecto_falso,
        "metrics": metricas,
        "method_comparison": metodos,
        "false_visual_alias": alias_falso,
        "observed_global_true": puntos_observados_globales_reales,
        "observed_global_estimated": puntos_observados_globales_estimados,
        "measurement_covariance": crear_covarianza_diagonal(SIGMAS_MEDICION),
        "pose_covariance": crear_covarianza_diagonal(SIGMAS_POSE),
        "landmark_covariance": crear_covarianza_diagonal(SIGMAS_LANDMARK),
    }
    return resultado
```

### 6.6.45.7. Validaciones finales

Las validaciones comprueban escenario, gating, matching, RANSAC, métricas y grafos.

#### Validar escenario

Comprueba dimensiones, identidades y número de observaciones.

```python
def validar_escenario(result):
    """Comprueba dimensiones, identidades y número de observaciones."""

    validar_pose(result["true_pose"], "pose real")
    validar_pose(result["estimated_pose"], "pose estimada")
    if len(result["landmarks"]) != 6:
        raise ValueError("El ejemplo debe contener seis landmarks.")
    if len(result["observations"]) != 7:
        raise ValueError("El ejemplo debe contener siete observaciones.")
    for nombre, landmark in result["landmarks"].items():
        validar_landmark(landmark, nombre)
    for nombre, medicion in result["observations"].items():
        validar_medicion(medicion, nombre)
```

#### Validar covarianzas

Comprueba covarianzas y gates geométricos.

```python
def validar_covarianzas(result):
    """Comprueba covarianzas y gates geométricos."""

    for clave in (
        "measurement_covariance",
        "pose_covariance",
        "landmark_covariance",
    ):
        matriz = result[clave]
        if not np.allclose(matriz, matriz.T, atol=1e-12):
            raise ValueError(f"{clave} debe ser simétrica.")
        if np.min(np.linalg.eigvalsh(matriz)) <= 0.0:
            raise ValueError(f"{clave} debe ser definida positiva.")

    for nombre_obs, fila in result["evaluations"].items():
        for nombre_lm, evaluacion in fila.items():
            if evaluacion["mahalanobis"] < 0.0:
                raise ValueError("Mahalanobis no puede ser negativo.")
            verdadero = result["true_associations"][nombre_obs]
            if verdadero == nombre_lm and verdadero is not None:
                if not evaluacion["inside_geometry_gate"]:
                    raise ValueError(
                        f"La asociación real {nombre_obs}-{nombre_lm} debe pasar el gate."
                    )
```

#### Validar matching

Comprueba asignación uno-a-uno, ambigüedad y falso alias.

```python
def validar_matching(result):
    """Comprueba asignación uno-a-uno, ambigüedad y falso alias."""

    global_map = result["global_assignment"]["associations"]
    asignados = [valor for valor in global_map.values() if valor is not None]
    if len(asignados) != len(set(asignados)):
        raise ValueError("El matching global debe ser uno-a-uno.")
    if result["method_comparison"]["independent_duplicates"] < 1:
        raise ValueError("El vecino independiente debe mostrar una duplicidad.")

    decisiones = result["decisions"]
    if decisiones["z4"]["status"] != "doubtful":
        raise ValueError("z4 debe representar la asociación dudosa.")
    if decisiones["z6"]["status"] != "new":
        raise ValueError("z6 debe quedar como observación nueva.")
    if decisiones["z5"]["landmark"] != "l5":
        raise ValueError("La geometría y el matching deben recuperar z5-l5.")

    alias = result["false_visual_alias"]
    if alias["landmark"] != "l2" or alias["inside_geometry_gate"]:
        raise ValueError("El alias z5-l2 debe ser visualmente fuerte y geométricamente falso.")
```

#### Validar ransac

Comprueba inliers, outliers y transformación estimada.

```python
def validar_ransac(result):
    """Comprueba inliers, outliers y transformación estimada."""

    ransac = result["ransac"]
    if not ransac["accepted"]:
        raise ValueError("RANSAC debe aceptar la hipótesis correcta.")
    if ransac["inlier_count"] != 5:
        raise ValueError("Se esperan cinco inliers deterministas.")
    if ransac["outlier_count"] != 2:
        raise ValueError("Se esperan dos outliers deterministas.")
    if ransac["rmse"] >= UMBRAL_RANSAC:
        raise ValueError("El RMSE de RANSAC debe quedar bajo el umbral.")
```

#### Validar metricas

Comprueba métricas y efecto de la asociación falsa.

```python
def validar_metricas(result):
    """Comprueba métricas y efecto de la asociación falsa."""

    metricas = result["metrics"]
    for clave in ("precision", "recall", "f1"):
        if not (0.0 <= metricas[clave] <= 1.0):
            raise ValueError(f"{clave} debe pertenecer a [0,1].")
    if metricas["false_positives"] != 0:
        raise ValueError("El método final no debe aceptar falsos positivos.")
    if metricas["true_positives"] != 5:
        raise ValueError("Se esperan cinco asociaciones aceptadas correctas.")

    efecto = result["false_effect"]
    if efecto["translation_shift_false"] <= 0.15:
        raise ValueError("La asociación falsa debe desplazar apreciablemente la pose.")
    if efecto["translation_shift_robust"] >= efecto["translation_shift_false"]:
        raise ValueError("Huber debe reducir el desplazamiento provocado por el falso factor.")
```

#### Validar grafos

Comprueba el grafo de candidatos y el grafo de factores.

```python
def validar_grafos(result):
    """Comprueba el grafo de candidatos y el grafo de factores."""

    candidatos = result["candidate_graph"]
    factores = result["factor_graph"]
    if candidatos.number_of_nodes() != 13:
        raise ValueError("El grafo bipartito debe contener trece nodos.")
    if factores.number_of_edges() != 5:
        raise ValueError("Solo cinco asociaciones deben convertirse en factores.")
    if any(
        datos.get("node_type") == "observation"
        for _, datos in factores.nodes(data=True)
    ):
        raise ValueError("El grafo de factores no debe contener nodos de observación.")
```

#### Validar resultados

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(result, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_escenario(result)
    validar_covarianzas(result)
    validar_matching(result)
    validar_ransac(result)
    validar_metricas(result)
    validar_grafos(result)

    if len(states) < 100:
        raise ValueError("La animación necesita al menos cien estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")

    decisiones = result["decisions"]
    conteos = {
        estado: sum(
            decision["status"] == estado
            for decision in decisiones.values()
        )
        for estado in ("correct", "doubtful", "false", "new", "rejected")
    }
    return {
        "landmark_count": len(result["landmarks"]),
        "observation_count": len(result["observations"]),
        "candidate_count": len(result["candidates"]),
        "geometry_candidate_count": int(
            np.sum(np.isfinite(result["cost_matrix"]))
        ),
        "accepted_count": sum(
            decision["accepted"] for decision in decisiones.values()
        ),
        "doubtful_count": conteos["doubtful"],
        "new_count": conteos["new"],
        "false_accepted_count": conteos["false"],
        "factor_count": result["factor_graph"].number_of_edges(),
        "independent_duplicates": result["method_comparison"]["independent_duplicates"],
        "global_duplicates": contar_duplicidades(
            result["global_assignment"]["associations"]
        ),
        "descriptor_accuracy": result["method_comparison"]["descriptor_accuracy"],
        "independent_accuracy": result["method_comparison"]["independent_accuracy"],
        "precision": result["metrics"]["precision"],
        "recall": result["metrics"]["recall"],
        "f1": result["metrics"]["f1"],
        "true_positives": result["metrics"]["true_positives"],
        "false_positives": result["metrics"]["false_positives"],
        "false_negatives": result["metrics"]["false_negatives"],
        "ransac_inliers": result["ransac"]["inlier_count"],
        "ransac_outliers": result["ransac"]["outlier_count"],
        "ransac_rmse": result["ransac"]["rmse"],
        "false_alias_descriptor_distance": result["false_visual_alias"]["descriptor_distance"],
        "false_alias_mahalanobis": result["false_visual_alias"]["mahalanobis"],
        "false_factor_weight": calcular_peso_huber(
            result["false_effect"]["false_factor"]["mahalanobis"]
        ),
        "false_pose_shift": result["false_effect"]["translation_shift_false"],
        "robust_pose_shift": result["false_effect"]["translation_shift_robust"],
        "state_count": len(states),
    }
```

---

### Resultados numéricos

#### Poses

| Pose | $x$ | $y$ | $\theta$ |
|---|---:|---:|---:|
| Real | `-4.100000 m` | `0.050000 m` | `6.000000°` |
| Estimada | `-3.960000 m` | `-0.080000 m` | `7.800000°` |

#### Landmarks

| Landmark | $x$ | $y$ |
|---|---:|---:|
| `l0` | `-1.200000 m` | `2.400000 m` |
| `l1` | `1.000000 m` | `4.200000 m` |
| `l2` | `3.500000 m` | `2.700000 m` |
| `l3` | `4.300000 m` | `-0.400000 m` |
| `l4` | `1.600000 m` | `-2.600000 m` |
| `l5` | `2.250000 m` | `-2.250000 m` |

#### Observaciones

| Observación | Procedencia real | Rango | Rumbo |
|---|---|---:|---:|
| `z0` | `l0` | `3.782626421 m` | `33.619400475°` |
| `z1` | `l1` | `6.515142584 m` | `32.336127989°` |
| `z2` | `l2` | `8.128757668 m` | `13.722856828°` |
| `z3` | `l3` | `8.372044936 m` | `-8.066485501°` |
| `z4` | `l4` | `6.315896913 m` | `-31.634295103°` |
| `z5` | `l5` | `6.703702688 m` | `-25.010626131°` |
| `z6` | `nueva` | `5.100000000 m` | `-44.000000000°` |

#### Candidatos visuales

| Observación | Landmark | Rango descriptor | Distancia descriptor | Mahalanobis | Gate geométrico | Coste | Alias falso |
|---|---|---:|---:|---:|:---:|---:|:---:|
| `z0` | `l0` | `1` | `0.028154` | `0.155988` | `sí` | `0.027576` | `no` |
| `z0` | `l1` | `2` | `1.196962` | `197.617772` | `no` | `2.357975` | `no` |
| `z0` | `l4` | `3` | `1.270651` | `636.069728` | `no` | `2.407101` | `no` |
| `z1` | `l1` | `1` | `0.029585` | `0.084659` | `sí` | `0.024503` | `no` |
| `z1` | `l0` | `2` | `1.202838` | `202.992043` | `no` | `2.361892` | `no` |
| `z1` | `l2` | `3` | `1.222343` | `103.484233` | `no` | `2.374895` | `no` |
| `z2` | `l2` | `1` | `0.029607` | `0.874374` | `sí` | `0.069105` | `no` |
| `z2` | `l3` | `2` | `1.180321` | `73.383503` | `no` | `2.346881` | `no` |
| `z2` | `l5` | `3` | `1.202011` | `259.720089` | `no` | `2.361340` | `no` |
| `z3` | `l3` | `1` | `0.028091` | `0.781590` | `sí` | `0.062856` | `no` |
| `z3` | `l2` | `2` | `1.202014` | `59.143064` | `no` | `2.361343` | `no` |
| `z3` | `l5` | `3` | `1.272515` | `125.829227` | `no` | `2.408343` | `no` |
| `z4` | `l5` | `1` | `0.153711` | `4.259880` | `sí` | `0.342988` | `no` |
| `z4` | `l4` | `2` | `0.647975` | `1.187010` | `sí` | `0.499003` | `no` |
| `z4` | `l2` | `3` | `1.210804` | `320.288043` | `no` | `2.367203` | `no` |
| `z5` | `l2` | `1` | `0.148207` | `221.920701` | `no` | `1.658804` | `sí` |
| `z5` | `l5` | `2` | `1.077806` | `0.905767` | `sí` | `0.769677` | `no` |
| `z5` | `l3` | `3` | `1.182447` | `91.990333` | `no` | `2.348298` | `no` |
| `z6` | `l3` | `1` | `0.292309` | `407.711254` | `no` | `1.754873` | `no` |
| `z6` | `l1` | `2` | `1.099865` | `757.756306` | `no` | `2.293243` | `no` |
| `z6` | `l2` | `3` | `1.130138` | `620.999295` | `no` | `2.313425` | `no` |

El alias perceptual deliberado es `z5-l2`:

```text
distancia de descriptor:
0.148206610

Mahalanobis:
221.920701420

umbral:
9.21

resultado:
rechazado geométricamente
```

#### Matriz de costes tras el gating

`∞` representa un candidato geométricamente incompatible.

| Observación | `l0` | `l1` | `l2` | `l3` | `l4` | `l5` |
|---|---:|---:|---:|---:|---:|---:|
| `z0` | `0.027576` | `∞` | `∞` | `∞` | `∞` | `∞` |
| `z1` | `∞` | `0.024503` | `∞` | `∞` | `∞` | `∞` |
| `z2` | `∞` | `∞` | `0.069105` | `∞` | `∞` | `∞` |
| `z3` | `∞` | `∞` | `∞` | `0.062856` | `∞` | `∞` |
| `z4` | `∞` | `∞` | `∞` | `∞` | `0.499003` | `0.342988` |
| `z5` | `∞` | `∞` | `∞` | `∞` | `∞` | `0.769677` |
| `z6` | `∞` | `∞` | `∞` | `∞` | `∞` | `∞` |

#### Matching independiente y global

| Observación | Real | Vecino independiente | Matching global | Estado final |
|---|---|---|---|---|
| `z0` | `l0` | `l0` | `l0` | `correct` |
| `z1` | `l1` | `l1` | `l1` | `correct` |
| `z2` | `l2` | `l2` | `l2` | `correct` |
| `z3` | `l3` | `l3` | `l3` | `correct` |
| `z4` | `l4` | `l5` | `l4` | `doubtful` |
| `z5` | `l5` | `l5` | `l5` | `correct` |
| `z6` | `nueva` | `nula` | `nula` | `new` |

El vecino independiente reutiliza `l5`:

```text
z4 → l5
z5 → l5
```

El matching global impone una asignación uno-a-uno:

```text
z4 → l4
z5 → l5
```

La asociación `z4-l4` es correcta, pero se conserva como dudosa y no se convierte en factor.

#### Decisiones finales

| Observación | Landmark | Estado | Aceptada | Verdad |
|---|---|---|:---:|---|
| `z0` | `l0` | `correct` | `sí` | `l0` |
| `z1` | `l1` | `correct` | `sí` | `l1` |
| `z2` | `l2` | `correct` | `sí` | `l2` |
| `z3` | `l3` | `correct` | `sí` | `l3` |
| `z4` | `l4` | `doubtful` | `no` | `l4` |
| `z5` | `l5` | `correct` | `sí` | `l5` |
| `z6` | `nula` | `new` | `no` | `nueva` |

#### RANSAC

| Par | Error | Clasificación |
|---|---:|---|
| `z0-l0` | `0.056258613 m` | `inlier` |
| `z1-l1` | `0.128251711 m` | `inlier` |
| `z2-l2` | `0.081126635 m` | `inlier` |
| `z3-l3` | `0.123474520 m` | `inlier` |
| `z4-l4` | `0.108677012 m` | `inlier` |
| `z5-l2` | `5.025492294 m` | `outlier` |
| `z6-l5` | `2.509691854 m` | `outlier` |

```text
hipótesis mínimas:
21

inliers:
5

outliers:
2

proporción de inliers:
0.714285714

RMSE:
0.103200498 m

aceptada:
sí
```

Los outliers son `z5-l2` y `z6-l5`.

#### Efecto del falso factor

```text
Mahalanobis del falso factor:
663.487518714

peso de Huber:
0.097056277

desplazamiento sin robustez:
0.260579180 m

cambio angular sin robustez:
7.425044385°

desplazamiento con Huber:
0.029505837 m

cambio angular con Huber:
0.842302329°
```

Huber reduce el daño, pero no convierte una asociación falsa en correcta.

#### Grafos creados

```text
grafo bipartito de candidatos:
13 nodos
21 aristas

grafo de factores:
7 nodos
5 aristas
```

El grafo de factores solo contiene las cinco asociaciones aceptadas:

```text
x0-l0
x0-l1
x0-l2
x0-l3
x0-l5
```

#### Métricas

| Métrica | Resultado |
|---|---:|
| Verdaderos positivos | `5` |
| Falsos positivos | `0` |
| Falsos negativos | `1` |
| Precision | `1.000000000` |
| Recall | `0.833333333` |
| F1 | `0.909090909` |
| Exactitud usando solo descriptor | `0.666666667` |
| Exactitud del vecino independiente | `0.833333333` |
| Duplicidades del vecino independiente | `1` |
| Duplicidades del matching global | `0` |

#### Resumen validado

```text
landmarks:
6

observaciones:
7

candidatos visuales:
21

candidatos tras gating:
7

aceptadas:
5

dudosas:
1

nuevas:
1

falsas aceptadas:
0

factores creados:
5

estados de la demostración:
118
```

La idea central es:

```text
el descriptor propone

Mahalanobis filtra

el matching global evita duplicidades

RANSAC verifica el conjunto

solo las asociaciones fiables
se convierten en factores
```

---

### 6.6.46. Resultado visual

![Asociación de datos: candidatos, gating, matching y verificación](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/06_asociacion_datos.png)

La figura muestra:

- la pose y los landmarks conocidos;
- las observaciones con ruido;
- el grafo bipartito de candidatos;
- los candidatos que superan o fallan el gate;
- la matriz de costes;
- la duplicidad del vecino independiente;
- el matching global uno-a-uno;
- la asociación dudosa `z4-l4`;
- el alias perceptual falso `z5-l2`;
- los inliers y outliers de RANSAC;
- las asociaciones que finalmente se convierten en factores.

El alias `z5-l2` parece correcto por apariencia, pero su Mahalanobis es muy superior al umbral.

La imagen deja claro que:

```text
la apariencia genera hipótesis

la geometría rechaza incompatibilidades

el matching resuelve conflictos

RANSAC comprueba la coherencia conjunta
```

---

### 6.6.47. Vídeo o demostración visual

[06_asociacion_datos.webm](https://github.com/user-attachments/assets/ec45dcc6-9c0a-4206-b697-56dcc5d69864)

El vídeo graba toda la demostración de principio a fin.

La secuencia muestra:

1. la aparición de los seis landmarks;
2. la creación de las siete observaciones;
3. la generación progresiva de los 21 candidatos visuales;
4. la evaluación de la innovación;
5. el cálculo de Mahalanobis;
6. la eliminación de candidatos fuera del gate;
7. la construcción fila a fila de la matriz de costes;
8. el vecino más cercano independiente;
9. la duplicidad `z4-l5` y `z5-l5`;
10. el matching global uno-a-uno;
11. la asociación dudosa `z4-l4`;
12. el alias perceptual `z5-l2`;
13. las 21 hipótesis mínimas de RANSAC;
14. la clasificación de cinco inliers y dos outliers;
15. las cinco asociaciones aceptadas;
16. la observación nueva `z6`;
17. el efecto de añadir el falso factor;
18. la comparación con Huber;
19. las métricas de precision, recall y F1.

Durante el alias perceptual aparecen:

```text
distancia de descriptor:
0.148207

Mahalanobis:
221.920701

decisión:
rechazado
```

Durante RANSAC aparecen:

```text
5 inliers

2 outliers

RMSE:
0.103200 m
```

Durante el análisis del falso factor aparecen:

```text
desplazamiento sin robustez:
0.260579 m

desplazamiento con Huber:
0.029506 m
```

El mensaje final es:

```text
el descriptor propone

el gate filtra

el matching resuelve

la geometría verifica

solo las asociaciones fiables
deben convertirse en aristas
```

---

### 6.6.48. Resumen rápido

- La asociación decide qué entidad produjo una observación.
- Detectar no significa identificar.
- Una observación puede asociarse a un landmark.
- También puede quedar sin asociación.
- Puede crear un landmark nuevo.
- Una asociación correcta añade información.
- Una asociación falsa añade una restricción inexistente.
- Una asociación dudosa debe conservar su ambigüedad.
- Los descriptores miden parecido.
- El parecido no garantiza identidad.
- La geometría predice la observación.
- La innovación compara medición y predicción.
- La covarianza de innovación incluye pose, landmark y sensor.
- Mahalanobis normaliza la discrepancia.
- El gating elimina candidatos imposibles.
- Un gate pequeño pierde matches.
- Un gate grande admite más falsos candidatos.
- El vecino más cercano es una aproximación local.
- El vecino Mahalanobis considera incertidumbre.
- El coste puede combinar apariencia y geometría.
- Una matriz de costes representa todas las opciones.
- El matching bipartito resuelve asociaciones globales.
- Las restricciones uno-a-uno evitan duplicidades.
- El algoritmo húngaro minimiza el coste global.
- Las asignaciones nulas representan rechazo o novedad.
- El ratio detecta candidatos poco distintivos.
- El match mutuo refuerza correspondencias.
- La consistencia temporal utiliza historial.
- La consistencia conjunta evalúa grupos.
- RANSAC verifica un modelo geométrico.
- Los inliers apoyan la hipótesis.
- Los outliers se rechazan.
- La geometría epipolar verifica matches 2D-2D.
- PnP verifica observaciones 2D-3D.
- El error de reproyección mide compatibilidad visual.
- ICP alterna asociación y estimación.
- Scan matching depende de correspondencias geométricas.
- Loop closure es asociación de lugares.
- El aliasing perceptual produce falsos candidatos.
- Una asociación falsa puede deformar el mapa.
- Una asociación perdida reduce información.
- Precision mide la calidad de las aceptadas.
- Recall mide cuántas correctas se recuperan.
- F1 equilibra precision y recall.
- Las asociaciones pueden tratarse probabilísticamente.
- JPDA distribuye probabilidad entre candidatos.
- MHT conserva varias historias.
- Los kernels robustos limitan outliers.
- La robustez no sustituye la verificación.
- Solo las asociaciones verificadas deben crear factores.

---

### 6.6.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa la asociación dentro del front-end |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Las asociaciones verificadas originan restricciones |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | Un cierre de ciclo es una asociación global de lugares |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam) | Define las entidades que deben asociarse |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#65-error-de-observaci%C3%B3n-pose-landmark) | Proporciona la innovación geométrica |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Una asociación aceptada crea un factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la compatibilidad medida-predicción |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Convierte residuos en costes |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Permite calcular Mahalanobis y gates |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Utiliza los factores derivados de asociaciones |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Propaga incertidumbre a la observación |
| ORB-SLAM3 | Asocia características, keyframes y puntos del mapa |
| OpenCV | Ofrece detectores, descriptores, matchers, PnP y RANSAC |
| Matching de descriptores | Genera candidatos visuales |
| Distancia de Hamming | Compara descriptores binarios |
| Ratio test | Rechaza matches ambiguos |
| Cross-check | Exige correspondencia mutua |
| Geometría epipolar | Verifica correspondencias entre imágenes |
| PnP | Estima pose a partir de matches 2D-3D |
| RANSAC | Rechaza correspondencias geométricamente incompatibles |
| ICP | Alterna asociación de puntos y estimación de transformación |
| Scan matching | Asocia estructuras entre escaneos |
| LiDAR SLAM | Utiliza puntos, líneas, planos y reflectores |
| Radar SLAM | Trabaja con detecciones ruidosas y ambiguas |
| AprilTags | Simplifican la identidad mediante códigos |
| Optical flow | Mantiene asociaciones temporales |
| Mapas semánticos | Añaden clase y contexto |
| Seguimiento multiobjeto | Utiliza asignación, JPDA y MHT |
| Algoritmo húngaro | Resuelve matching uno-a-uno |
| Mahalanobis | Mide compatibilidad normalizada |
| JCBB | Evalúa compatibilidad conjunta |
| Kernels robustos | Limitan el efecto de asociaciones incorrectas |
| Matriz de confusión | Evalúa verdaderos y falsos matches |
| Precision, recall y F1 | Resumen la calidad de la asociación |

---

### 6.6.50. Siguiente lectura recomendada

Después de comprender la asociación de datos, la continuidad natural es:

```text
observación
→ candidatos

candidatos
→ gating

gating
→ matching

matching
→ verificación geométrica

verificación
→ asociación aceptada

asociación
→ factor del grafo

factores
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **RANSAC y estimación robusta**  
   Para verificar correspondencias con modelos geométricos.

2. **Geometría epipolar**  
   Para comprobar matches entre dos imágenes.

3. **PnP**  
   Para estimar una pose a partir de asociaciones 2D-3D.

4. **ICP y scan matching**  
   Para estudiar asociaciones entre nubes de puntos.

5. **Asociación probabilística**  
   Para conservar incertidumbre de identidad.

6. **JPDA y MHT**  
   Para seguimiento con múltiples candidatos.

7. **JCBB**  
   Para comprobar compatibilidad conjunta en SLAM.

8. **Loop closure robusto**  
   Para aplicar asociación global de lugares sin deformar el mapa.

> **Idea de continuidad:**  
> La asociación de datos decide qué observaciones representan la misma entidad física. Los descriptores y la proximidad generan candidatos, la incertidumbre elimina opciones incompatibles, el matching resuelve conflictos y la geometría verifica el resultado. Solo después de estas comprobaciones una correspondencia debe convertirse en una arista del grafo. Esta separación entre propuesta y verificación es fundamental para evitar que una asociación falsa deforme toda la solución de SLAM.

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

Los mínimos cuadrados ordinarios funcionan bien cuando las mediciones son correctas y el ruido se aproxima al modelo previsto.

El problema aparece cuando una medición es falsa, una asociación de datos es incorrecta o un cierre de bucle conecta lugares diferentes.

En mínimos cuadrados, cada factor aporta un coste proporcional al cuadrado de su error:

```math
F_i
=
\frac{1}{2}
e_i^T
\Omega_i
e_i
```

Si definimos:

```math
s_i
=
e_i^T
\Omega_i
e_i
```

entonces:

```math
F_i
=
\frac{1}{2}s_i
```

El crecimiento cuadrático hace que un residuo grande tenga una influencia muy elevada.

```text
error pequeño:
coste pequeño

error doble:
coste cuatro veces mayor

error diez veces mayor:
coste cien veces mayor
```

Esta propiedad es útil cuando los residuos grandes son consecuencia de una mala estimación corregible.

Sin embargo, resulta peligrosa cuando el residuo pertenece a una medición falsa.

Una función robusta sustituye el coste cuadrático por:

```math
F_i
=
\rho(s_i)
```

donde:

```math
\rho
```

crece más lentamente para errores grandes.

La finalidad no es eliminar automáticamente las mediciones falsas.

La finalidad es:

```text
reducir su influencia

evitar que dominen la solución

permitir que las mediciones coherentes
determinen la estimación
```

```mermaid
flowchart LR
    M["Mediciones"]
    E["Residuos"]
    S["Error ponderado s"]
    Q["Coste cuadrático"]
    R["Coste robusto"]
    W["Peso robusto"]
    H["Hessiana y gradiente"]
    O["Optimización"]
    X["Estado corregido"]

    M --> E
    E --> S
    S --> Q
    S --> R
    R --> W
    W --> H
    H --> O
    O --> X

    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

La idea central es:

```text
mínimos cuadrados:
todos los residuos crecen cuadráticamente

función robusta:
los residuos pequeños conservan su peso

los residuos grandes reciben menos influencia
```

---

### 6.7.1. Qué problema resuelven las funciones robustas

En un problema ideal, todas las restricciones son correctas.

En un problema real pueden aparecer:

- asociaciones de datos falsas;
- cierres de bucle incorrectos;
- características visuales mal emparejadas;
- retornos espurios de LiDAR;
- objetos dinámicos;
- errores de calibración;
- fallos de sincronización;
- detecciones semánticas incorrectas;
- ruido no gaussiano;
- mediciones saturadas.

Una única arista falsa puede introducir un residuo mucho mayor que el resto.

Sin robustez, el optimizador puede deformar muchas variables para reducir ese único error.

---

### 6.7.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. explicar por qué el coste cuadrático es sensible a outliers;
2. distinguir ruido normal y medición falsa;
3. definir una función de pérdida robusta;
4. definir un M-estimador;
5. interpretar la función de influencia;
6. interpretar una función de peso;
7. relacionar pérdida, influencia y peso;
8. calcular un error de Mahalanobis;
9. distinguir residuo vectorial y norma escalar;
10. explicar el papel del parámetro de escala;
11. definir el kernel de Huber;
12. derivar su peso;
13. interpretar su región cuadrática;
14. interpretar su región lineal;
15. definir la pérdida de Cauchy;
16. definir la pérdida de Tukey;
17. definir Geman-McClure;
18. comparar kernels convexos y no convexos;
19. explicar IRLS;
20. ensamblar un sistema ponderado;
21. modificar Hessiana y gradiente;
22. distinguir peso estadístico y robusto;
23. explicar el blanqueado de residuos;
24. relacionar el umbral con la incertidumbre;
25. reconocer una elección incorrecta de escala;
26. distinguir hard rejection y downweighting;
27. interpretar el peso de un outlier;
28. explicar por qué robustez no corrige asociaciones;
29. comparar optimización normal y robusta;
30. analizar un falso loop closure;
31. interpretar curvas de penalización;
32. interpretar curvas de influencia;
33. interpretar curvas de peso;
34. explicar DCS;
35. explicar switchable constraints;
36. explicar max-mixtures;
37. relacionar robustez y asociación de datos;
38. relacionar robustez y RANSAC;
39. relacionar robustez y SLAM real;
40. reconocer problemas de convergencia;
41. explicar continuation o graduated non-convexity;
42. interpretar la energía total;
43. analizar costes por tipo de factor;
44. reconocer errores comunes;
45. preparar el código del apartado;
46. interpretar la figura comparativa;
47. planificar la animación;
48. definir métricas de evaluación;
49. conectar el tema con loop closure;
50. preparar la siguiente fase del temario.

---

### 6.7.3. Mínimos cuadrados ordinarios

El coste clásico es:

```math
F(Y)
=
\frac{1}{2}
\sum_i
e_i(Y)^T
\Omega_i
e_i(Y)
```

donde:

- $Y$ es el estado;
- $e_i$ es el residuo del factor;
- $\Omega_i$ es su matriz de información.

Si:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

el coste escalar del factor es:

```math
F_i
=
\frac{1}{2}r_i^2
```

---

### 6.7.4. Crecimiento cuadrático

La penalización cuadrática es:

```math
\rho_{\mathrm{LS}}(r)
=
\frac{1}{2}r^2
```

Ejemplo:

| Residuo normalizado | Coste |
|---:|---:|
| \(1\) | \(0.5\) |
| \(2\) | \(2\) |
| \(5\) | \(12.5\) |
| \(10\) | \(50\) |
| \(20\) | \(200\) |

Un único residuo de magnitud veinte puede superar el coste combinado de muchas mediciones correctas.

---

### 6.7.5. Ruido frente a outlier

El ruido ordinario representa una perturbación pequeña alrededor de la medición correcta.

Un outlier puede proceder de un mecanismo diferente.

```text
ruido:
misma correspondencia física
medición ligeramente perturbada

outlier:
correspondencia física incorrecta
o fallo del sensor
```

Una distribución gaussiana no describe bien ambos fenómenos a la vez.

---

### 6.7.6. Ejemplo de una arista falsa

Supongamos una trayectoria:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4
```

y una falsa restricción:

```text
x0 ───────────── x4
```

que afirma que:

```math
x_0
```

y:

```math
x_4
```

están próximos cuando en realidad no lo están.

El optimizador cuadrático puede doblar la trayectoria para satisfacer esa arista.

---

### 6.7.7. Qué es una función robusta

Una función robusta sustituye:

```math
\frac{1}{2}r^2
```

por:

```math
\rho(r)
```

o, según la implementación:

```math
\rho(s)
```

con:

```math
s=r^2
```

Es importante comprobar qué argumento espera cada biblioteca.

---

### 6.7.8. M-estimadores

Un M-estimador busca:

```math
Y^*
=
\arg\min_Y
\sum_i
\rho(r_i(Y))
```

La función:

```math
\rho
```

determina cuánto contribuye cada residuo.

Los mínimos cuadrados son un caso particular:

```math
\rho(r)
=
\frac{1}{2}r^2
```

---

### 6.7.9. Función de influencia

La función de influencia es:

```math
\psi(r)
=
\frac{d\rho(r)}{dr}
```

Indica cómo cambia el coste cuando aumenta el residuo.

Para mínimos cuadrados:

```math
\psi_{\mathrm{LS}}(r)
=
r
```

La influencia crece sin límite.

---

### 6.7.10. Función de peso

El peso robusto puede definirse como:

```math
w(r)
=
\frac{\psi(r)}{r}
```

para:

```math
r\neq0
```

En el origen se utiliza el límite correspondiente.

Para mínimos cuadrados:

```math
w_{\mathrm{LS}}(r)
=
1
```

Todos los factores conservan su peso completo.

---

### 6.7.11. Relación entre pérdida, influencia y peso

Las tres funciones describen aspectos diferentes.

```text
ρ(r):
penalización acumulada

ψ(r):
influencia instantánea

w(r):
factor multiplicativo aplicado
al sistema lineal
```

La relación es:

```math
\psi(r)
=
w(r)r
```

---

### 6.7.12. Residuo normalizado

La robustez debe aplicarse a un residuo escalado por su incertidumbre.

Para un residuo vectorial:

```math
e_i
```

se calcula:

```math
s_i
=
e_i^T
\Omega_i
e_i
```

y:

```math
r_i
=
\sqrt{s_i}
```

El valor:

```math
r_i
```

es adimensional si la covarianza y las unidades son coherentes.

---

### 6.7.13. Blanqueado del residuo

Si:

```math
\Omega_i
=
L_i^TL_i
```

el residuo blanqueado es:

```math
\tilde e_i
=
L_i e_i
```

Entonces:

```math
s_i
=
\tilde e_i^T\tilde e_i
```

y:

```math
r_i
=
\left\|
\tilde e_i
\right\|_2
```

La función robusta debe trabajar sobre esta discrepancia normalizada.

---

### 6.7.14. Peso estadístico y peso robusto

La matriz de información representa confianza estadística:

```math
\Omega_i
```

El peso robusto depende del residuo actual:

```math
w_i
```

La información efectiva puede escribirse como:

```math
\Omega_i^{\mathrm{ef}}
=
w_i\Omega_i
```

Ambos conceptos no son equivalentes.

---

### 6.7.15. Kernel de Huber

La pérdida de Huber es cuadrática cerca del origen y lineal para residuos grandes.

Para un umbral:

```math
\delta>0
```

se define:

```math
\rho_{\mathrm{Huber}}(r)
=
\begin{cases}
\frac{1}{2}r^2,
&
|r|\le\delta
\\
\delta
\left(
|r|-\frac{1}{2}\delta
\right),
&
|r|>\delta
\end{cases}
```

---

### 6.7.16. Influencia de Huber

La influencia es:

```math
\psi_{\mathrm{Huber}}(r)
=
\begin{cases}
r,
&
|r|\le\delta
\\
\delta\operatorname{sign}(r),
&
|r|>\delta
\end{cases}
```

La influencia queda limitada por:

```math
\delta
```

---

### 6.7.17. Peso de Huber

El peso es:

```math
w_{\mathrm{Huber}}(r)
=
\begin{cases}
1,
&
|r|\le\delta
\\
\frac{\delta}{|r|},
&
|r|>\delta
\end{cases}
```

Ejemplo con:

```math
\delta=2.5
```

| \(r\) | Peso |
|---:|---:|
| \(0.5\) | \(1\) |
| \(2\) | \(1\) |
| \(2.5\) | \(1\) |
| \(5\) | \(0.5\) |
| \(10\) | \(0.25\) |

---

### 6.7.18. Interpretación de Huber

Huber conserva mínimos cuadrados para residuos compatibles.

```text
residuo pequeño:
se considera ruido normal

residuo grande:
se considera potencialmente atípico
```

No elimina completamente el factor.

Reduce su influencia progresivamente.

---

### 6.7.19. Huber como función convexa

La pérdida de Huber es convexa.

Esto ofrece ventajas:

- comportamiento estable;
- ausencia de máximos locales creados por la pérdida;
- transición suave;
- optimización sencilla mediante IRLS.

Sin embargo, un outlier muy grande sigue teniendo influencia no nula.

---

### 6.7.20. Pérdida de Cauchy

Una forma común es:

```math
\rho_{\mathrm{Cauchy}}(r)
=
\frac{c^2}{2}
\log
\left(
1+\frac{r^2}{c^2}
\right)
```

La influencia es:

```math
\psi_{\mathrm{Cauchy}}(r)
=
\frac{r}
{1+r^2/c^2}
```

El peso es:

```math
w_{\mathrm{Cauchy}}(r)
=
\frac{1}
{1+r^2/c^2}
```

---

### 6.7.21. Interpretación de Cauchy

Para residuos grandes:

```math
w_{\mathrm{Cauchy}}(r)
\rightarrow0
```

La influencia disminuye.

Cauchy es más agresiva que Huber con outliers grandes.

También puede introducir mayor no linealidad.

---

### 6.7.22. Pérdida de Tukey

La pérdida biweight de Tukey tiene influencia nula fuera de un intervalo.

Para:

```math
|r|\le c
```

su peso es:

```math
w_{\mathrm{Tukey}}(r)
=
\left(
1-\frac{r^2}{c^2}
\right)^2
```

Para:

```math
|r|>c
```

se cumple:

```math
w_{\mathrm{Tukey}}(r)
=
0
```

---

### 6.7.23. Interpretación de Tukey

Tukey puede desconectar completamente un factor.

Esto resulta útil para outliers claros.

También puede ser peligroso:

- un factor correcto puede recibir peso cero;
- una inicialización mala puede eliminar información útil;
- la función es no convexa;
- aparecen más mínimos locales.

---

### 6.7.24. Geman-McClure

Una forma habitual es:

```math
\rho_{\mathrm{GM}}(r)
=
\frac{r^2}
{2\left(
1+r^2/c^2
\right)}
```

Su peso disminuye rápidamente para residuos grandes.

Es una función redescendente.

La influencia vuelve hacia cero cuando:

```math
|r|\rightarrow\infty
```

---

### 6.7.25. Funciones redescendentes

Una función es redescendente cuando:

```math
\psi(r)
\rightarrow0
```

para residuos muy grandes.

Ejemplos:

- Tukey;
- Cauchy;
- Geman-McClure.

Estas funciones pueden ignorar prácticamente un outlier extremo.

La contrapartida es una optimización más difícil.

---

### 6.7.26. Comparación conceptual de kernels

| Kernel | Cuadrático cerca de cero | Influencia limitada | Influencia tiende a cero | Convexo |
|---|:---:|:---:|:---:|:---:|
| Mínimos cuadrados | Sí | No | No | Sí |
| Huber | Sí | Sí | No | Sí |
| Cauchy | Sí | Sí | Sí | No globalmente |
| Tukey | Sí | Sí | Sí | No |
| Geman-McClure | Sí | Sí | Sí | No |

No existe un kernel universalmente mejor.

---

### 6.7.27. Parámetro de escala

Cada función robusta contiene un parámetro:

```math
\delta
```

o:

```math
c
```

Este parámetro define cuándo un residuo deja de considerarse normal.

```text
escala grande:
poca robustez

escala pequeña:
muchos factores pierden peso
```

---

### 6.7.28. Escala y unidades

El umbral debe aplicarse a residuos normalizados.

No es equivalente utilizar:

```text
2.5 metros

2.5 radianes

2.5 desviaciones típicas
```

La opción coherente suele ser trabajar sobre:

```math
r
=
\sqrt{e^T\Omega e}
```

---

### 6.7.29. Elección del umbral

El umbral depende de:

- modelo de ruido;
- dimensión del residuo;
- calidad de la inicialización;
- cantidad esperada de outliers;
- tipo de sensor;
- objetivo de precisión y recall;
- kernel elegido.

No debe seleccionarse únicamente para obtener una figura visualmente agradable.

---

### 6.7.30. IRLS

IRLS significa *Iteratively Reweighted Least Squares*.

La idea es convertir el problema robusto en una secuencia de mínimos cuadrados ponderados.

En cada iteración:

1. se calculan residuos;
2. se calculan errores normalizados;
3. se calculan pesos robustos;
4. se ensambla el sistema ponderado;
5. se resuelve el incremento;
6. se actualiza el estado;
7. se repite.

---

### 6.7.31. Sistema lineal robusto

La linealización de un factor es:

```math
e_i(Y\oplus\Delta Y)
\approx
e_i
+
J_i\Delta Y
```

Con peso robusto:

```math
\tilde\Omega_i
=
w_i\Omega_i
```

La Hessiana aproximada es:

```math
H
=
\sum_i
J_i^T
\tilde\Omega_i
J_i
```

El gradiente es:

```math
g
=
\sum_i
J_i^T
\tilde\Omega_i
e_i
```

---

### 6.7.32. Actualización de pesos

Los pesos dependen del estado actual.

```math
w_i
=
w
\left(
r_i(Y)
\right)
```

Después de actualizar el estado, los residuos cambian.

Por tanto, los pesos deben recalcularse.

No son constantes del problema.

---

### 6.7.33. Coste mostrado y sistema resuelto

Conviene distinguir:

```text
coste cuadrático original

coste robusto real

coste del sistema ponderado local
```

No siempre son numéricamente idénticos.

La aceptación de un paso debe evaluarse con el objetivo robusto que realmente se desea minimizar.

---

### 6.7.34. Hard rejection

Otra estrategia es descartar factores cuando:

```math
r_i>\tau
```

Esto equivale a un peso binario:

```math
w_i
=
\begin{cases}
1,&r_i\le\tau\\
0,&r_i>\tau
\end{cases}
```

Es sencillo, pero discontinuo.

Un factor situado cerca del umbral puede alternar entre activo e inactivo.

---

### 6.7.35. Robustez frente a rechazo previo

La robustez y el rechazo previo cumplen funciones diferentes.

```text
asociación de datos:
intenta evitar factores falsos

RANSAC:
verifica correspondencias antes de optimizar

kernel robusto:
limita factores atípicos que permanecen
```

La mejor práctica suele combinar las tres capas.

---

### 6.7.36. Robustez no corrige la identidad

Una función robusta no descubre que:

```math
z_k
```

debería conectarse a:

```math
l_m
```

en lugar de:

```math
l_j
```

Solo reduce el efecto de la arista existente.

```text
factor falso:
sigue siendo falso

peso pequeño:
solo reduce el daño
```

---

### 6.7.37. Loop closure falso

Un falso cierre de bucle suele tener gran alcance.

Conecta regiones separadas del grafo.

Aunque su peso robusto disminuya, puede alterar:

- orientación global;
- escala local;
- forma de la trayectoria;
- posiciones de landmarks;
- otros residuos.

Por ello, los cierres de bucle necesitan verificación geométrica fuerte.

---

### 6.7.38. Asociación falsa pose-landmark

Una observación conectada al landmark equivocado puede producir un residuo elevado.

Con Huber:

```math
w
=
\frac{\delta}{r}
```

si:

```math
r>\delta
```

El factor sigue contribuyendo, pero con menor información efectiva.

---

### 6.7.39. Objetos dinámicos

Un objeto móvil puede generar observaciones coherentes durante varios instantes y después convertirse en outlier respecto a un mapa estático.

Las funciones robustas pueden reducir su influencia.

Sin embargo, un modelo explícito de objetos dinámicos suele ser preferible.

---

### 6.7.40. Switchable constraints

Las *switchable constraints* introducen una variable adicional:

```math
s_i
```

que controla la activación del factor.

El residuo puede convertirse en:

```math
s_i e_i
```

y se añade un prior que favorece:

```math
s_i\approx1
```

Si el factor es incompatible, la optimización puede llevar:

```math
s_i\rightarrow0
```

---

### 6.7.41. Dynamic Covariance Scaling

DCS modifica dinámicamente la información del factor según su error.

La idea es:

```text
residuo pequeño:
información casi original

residuo grande:
información reducida
```

Está especialmente relacionado con restricciones falsas en pose graph SLAM.

---

### 6.7.42. Max-mixtures

Un modelo max-mixture representa varias hipótesis de ruido.

Por ejemplo:

```text
hipótesis inlier:
covarianza pequeña

hipótesis outlier:
covarianza grande
```

La optimización selecciona la componente que explica mejor el residuo.

Es una alternativa probabilística a un único kernel.

---

### 6.7.43. Graduated non-convexity

Las pérdidas no convexas pueden ser difíciles desde una mala inicialización.

Una estrategia es comenzar con una función más suave o convexa y aumentar gradualmente la robustez.

```text
inicio:
problema fácil

iteraciones posteriores:
penalización más selectiva
```

Esto se conoce como *graduated non-convexity* o continuación.

---

### 6.7.44. Errores comunes

#### Aplicar robustez al residuo sin normalizar

Las unidades dominan el peso.

#### Confundir \(r\) con \(r^2\)

Una implementación puede esperar norma y otra error cuadrático.

#### Utilizar el mismo umbral para factores diferentes

Odometría, reproyección y rango-rumbo tienen escalas distintas.

#### Multiplicar dos veces por la información

Se sobrepondera el factor.

#### Aplicar el peso solo al coste

También debe afectar Hessiana y gradiente.

#### Aplicar el peso solo a la Hessiana

El sistema deja de corresponder al objetivo.

#### No recalcular pesos

IRLS requiere actualizar pesos tras cambiar el estado.

#### Usar el residuo crudo en lugar del Mahalanobis

No se tiene en cuenta la covarianza.

#### Elegir un umbral demasiado grande

La solución se aproxima a mínimos cuadrados ordinarios.

#### Elegir un umbral demasiado pequeño

Incluso los inliers pierden peso.

#### Usar una pérdida redescendente con mala inicialización

Factores correctos pueden desconectarse prematuramente.

#### Confiar en Huber para resolver asociaciones

El kernel no cambia la identidad del factor.

#### No verificar loop closures

Un cierre falso puede conservar influencia suficiente para deformar el mapa.

#### No separar coste por tipo de factor

No se identifica qué familia domina la solución.

#### Comparar únicamente el coste robusto final

También deben medirse errores de trayectoria y mapa.

#### No mostrar los pesos finales

Se pierde información sobre qué factores fueron considerados atípicos.

#### No comprobar el rango de los pesos

Los pesos deben ser finitos y no negativos.

#### Permitir pesos mayores que uno sin intención

Algunas convenciones pueden amplificar factores.

#### No validar continuidad en el umbral

La pérdida y su derivada deben coincidir en la transición.

#### Utilizar grados en una covarianza angular expresada en radianes

La escala robusta queda distorsionada.

#### No revisar la matriz de información

Una covarianza irreal puede hacer que un inlier parezca outlier.

#### No utilizar damping

La combinación de robustez y no linealidad puede requerir Levenberg-Marquardt.

#### Aceptar pasos usando el coste cuadrático

La optimización robusta debe comparar el objetivo robusto.

#### No conservar la solución no robusta

La comparación ayuda a entender el efecto real del kernel.

#### Usar una sola medición falsa demasiado obvia

El ejemplo debe mostrar un caso que realmente deforme la solución no robusta.

#### Ocultar el falso factor en la visualización

Debe distinguirse claramente del resto.

#### Dibujar únicamente la trayectoria final

También conviene mostrar residuos, pesos y curvas de penalización.

#### Confundir robustez con regularización

La regularización limita el estado; la robustez limita la influencia de residuos.

#### No comprobar simetría de la Hessiana

El sistema ponderado debe conservar su estructura.

#### No comprobar convergencia

Una pérdida robusta no garantiza convergencia automática.

---

### 6.7.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `07_funciones_robustas.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/07_funciones_robustas.py)

El script construye un ejemplo determinista para comparar:

```text
referencia limpia:
grafo sin la arista falsa

mínimos cuadrados:
grafo completo con peso unitario

optimización robusta:
grafo completo con kernel de Huber
```

El pose graph contiene:

```text
16 poses

15 factores de odometría

1 prior

1 cierre de bucle correcto

1 cierre de bucle falso

18 factores totales

48 variables escalares
```

Su estructura conceptual es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x15
│                       │
└── cierre correcto ────┘

x3 ─── cierre falso ─── x11
```

El cierre falso afirma que dos poses lejanas están casi coincidiendo:

```math
z_{\mathrm{falso}}
=
\begin{bmatrix}
0.18\ \mathrm{m}\\
-0.12\ \mathrm{m}\\
1.5^\circ
\end{bmatrix}
```

El coste cuadrático utiliza:

```math
F_{\mathrm{LS}}
=
\frac{1}{2}
\sum_i r_i^2
```

donde:

```math
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
```

La optimización robusta utiliza Huber:

```math
\rho_{\mathrm{Huber}}(r)
=
\begin{cases}
\frac{1}{2}r^2,
&
|r|\le\delta
\\
\delta
\left(
|r|-\frac{1}{2}\delta
\right),
&
|r|>\delta
\end{cases}
```

con:

```math
\delta=1
```

El peso IRLS es:

```math
w_{\mathrm{Huber}}(r)
=
\begin{cases}
1,
&
|r|\le\delta
\\
\frac{\delta}{|r|},
&
|r|>\delta
\end{cases}
```

Los parámetros deterministas del ejemplo son:

```python
INDICE_FALSO_DESTINO = 11
EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 35
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER = 1.0
ESCALA_KERNEL = 1.0

SIGMAS_PRIOR = np.array([0.015, 0.015, np.deg2rad(0.30)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.085, 0.075, np.deg2rad(1.8)], dtype=float)
SIGMAS_LOOP_CORRECTO = np.array([0.045, 0.045, np.deg2rad(0.75)], dtype=float)
SIGMAS_LOOP_FALSO = np.array([0.040, 0.040, np.deg2rad(0.65)], dtype=float)

SESGO_ESCALA = 1.012
SESGO_LATERAL = 0.007
SESGO_ANGULAR_GRADOS = 0.28


```

No se utilizan números aleatorios.

---

### Funciones utilizadas

Las siguientes funciones pertenecen al script principal.

No se incluyen las funciones destinadas únicamente a construir estados de la demostración ni el punto de entrada que lanza la representación.


### 6.7.45.1. Operaciones en $SE(2)$


Este bloque define la geometría utilizada para componer poses, invertir transformaciones, calcular movimientos relativos y aplicar incrementos locales.

#### Normalización angular

Normaliza un ángulo al intervalo [-pi, pi).

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

#### Validar pose

Valida una pose plana (x, y, theta).

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)
    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

#### Validar trayectoria

Valida una colección de poses con forma (N, 3).

```python
def validar_trayectoria(trayectoria, nombre="trayectoria"):
    """Valida una colección de poses con forma (N, 3)."""

    trayectoria = np.asarray(trayectoria, dtype=float)
    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if len(trayectoria) < 2:
        raise ValueError(f"{nombre} debe contener al menos dos poses.")
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = trayectoria.copy()
    resultado[:, 2] = np.array(
        [normalizar_angulo(valor) for valor in resultado[:, 2]],
        dtype=float,
    )
    return resultado
```

#### Conversión de pose a matriz de $SE(2)$

Convierte una pose 2D en una matriz homogénea de SE(2).

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea de SE(2)."""

    x, y, theta = validar_pose(pose)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array(
        [
            [c, -s, x],
            [s, c, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

#### Conversión de matriz de $SE(2)$ a pose

Convierte una matriz homogénea de SE(2) en una pose.

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea de SE(2) en una pose."""

    matriz = np.asarray(matriz, dtype=float)
    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no es homogénea.")

    return validar_pose(
        np.array(
            [
                matriz[0, 2],
                matriz[1, 2],
                np.arctan2(matriz[1, 0], matriz[0, 0]),
            ],
            dtype=float,
        )
    )
```

#### Composición de poses en $SE(2)$

Calcula pose_a ⊕ pose_b.

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

#### Inversión de una pose

Calcula la transformación inversa de una pose.

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

#### Movimiento relativo entre dos poses

Calcula pose_origen⁻¹ ⊕ pose_destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

#### Aplicación de un incremento local

Aplica una perturbación local por la derecha.

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica una perturbación local por la derecha."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento"),
    )
```

### 6.7.45.2. Covarianzas, trayectoria y mediciones


Estas funciones crean la trayectoria real, generan una odometría con deriva determinista y producen los cierres correcto y falso.

#### Creación de una covarianza diagonal

Crea una covarianza diagonal a partir de desviaciones estándar.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.shape != (3,):
        raise ValueError("Se requieren tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Cálculo de la matriz de información

Valida e invierte una covarianza 3x3.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una covarianza 3x3."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma 3x3.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

#### Creación de la trayectoria real

Crea una trayectoria cerrada suave para comparar los optimizadores.

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria cerrada suave para comparar los optimizadores."""

    numero_poses = int(numero_poses)
    if numero_poses < 10:
        raise ValueError("Se requieren al menos diez poses.")

    parametro = np.linspace(
        0.0,
        2.0 * np.pi,
        numero_poses,
        endpoint=False,
        dtype=float,
    )
    x = 4.7 * np.cos(parametro) + 0.42 * np.cos(2.0 * parametro)
    y = 3.25 * np.sin(parametro) - 0.22 * np.sin(2.0 * parametro)

    x -= x[0]
    y -= y[0]

    dx = -4.7 * np.sin(parametro) - 0.84 * np.sin(2.0 * parametro)
    dy = 3.25 * np.cos(parametro) - 0.44 * np.cos(2.0 * parametro)
    theta = np.arctan2(dy, dx)

    trayectoria = np.column_stack((x, y, theta))
    return validar_trayectoria(trayectoria, "trayectoria real")
```

#### Creación de las mediciones de odometría

Genera odometría determinista con deriva suave.

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva suave."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.003 * np.sin(0.47 * indice)
        error_longitudinal = 0.005 * np.cos(0.31 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.73 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS + 0.10 * np.sin(0.57 * indice)
        )

        medida = ideal.copy()
        medida[0] = escala * ideal[0] + error_longitudinal
        medida[1] = escala * ideal[1] + error_lateral
        medida[2] = normalizar_angulo(ideal[2] + error_angular)

        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": validar_trayectoria(np.asarray(ideales), "odometría ideal"),
        "measured": validar_trayectoria(np.asarray(medidas), "odometría medida"),
    }
```

#### Integración de la odometría

Integra una secuencia de movimientos relativos.

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de movimientos relativos."""

    pose_actual = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")
    poses = [pose_actual.copy()]

    for medicion in mediciones:
        pose_actual = componer_poses_se2(pose_actual, medicion)
        poses.append(pose_actual.copy())

    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

#### Medición del cierre correcto

Crea el cierre correcto entre la última y la primera pose.

```python
def crear_medicion_cierre_correcto(trayectoria_real):
    """Crea el cierre correcto entre la última y la primera pose."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    medicion = calcular_movimiento_relativo(
        trayectoria_real[-1],
        trayectoria_real[0],
    )
    ruido = np.array([0.010, -0.008, np.deg2rad(0.18)], dtype=float)
    return componer_poses_se2(medicion, ruido)
```

#### Medición del cierre falso

Crea una medición falsa que afirma que dos poses lejanas coinciden.

```python
def crear_medicion_cierre_falso():
    """Crea una medición falsa que afirma que dos poses lejanas coinciden."""

    return np.array([0.18, -0.12, np.deg2rad(1.5)], dtype=float)
```

### 6.7.45.3. Creación y gestión del pose graph


Este bloque crea los nodos y factores del grafo.

El prior se guarda como factor unario.

La odometría y los cierres se almacenan como aristas con medición, covarianza, información y metadatos.

#### Creación del pose graph

Crea el pose graph con prior, odometría y dos cierres.

```python
def crear_pose_graph_robusto(
    trayectoria_real,
    odometria,
    estimacion_inicial,
    incluir_factor_falso=True,
):
    """Crea el pose graph con prior, odometría y dos cierres."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    estimacion_inicial = validar_trayectoria(
        estimacion_inicial,
        "estimación inicial",
    )
    odometria = validar_trayectoria(odometria, "odometría")

    if len(odometria) != len(trayectoria_real) - 1:
        raise ValueError("La odometría debe conectar poses consecutivas.")

    graph = nx.Graph()
    variable_order = [f"x{indice}" for indice in range(len(trayectoria_real))]

    for indice, nombre in enumerate(variable_order):
        graph.add_node(
            nombre,
            node_type="pose",
            index=indice,
            true_pose=trayectoria_real[indice].copy(),
            initial_estimate=estimacion_inicial[indice].copy(),
            estimate=estimacion_inicial[indice].copy(),
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    graph.graph["prior"] = {
        "factor_name": "prior_x0",
        "factor_type": "prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior,
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    factor_order = []
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)
    info_odom = calcular_matriz_informacion(cov_odom)

    for indice, medicion in enumerate(odometria, start=1):
        origen = f"x{indice - 1}"
        destino = f"x{indice}"
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            origen,
            destino,
            factor_name=nombre,
            factor_type="odometry",
            variables=(origen, destino),
            measurement=medicion.copy(),
            covariance=cov_odom.copy(),
            information=info_odom.copy(),
            robust_kernel=None,
            is_false=False,
        )
        factor_order.append(nombre)

    cov_correcto = crear_covarianza_diagonal(SIGMAS_LOOP_CORRECTO)
    nombre_correcto = f"loop_{len(trayectoria_real) - 1}_0_correcto"
    graph.add_edge(
        f"x{len(trayectoria_real) - 1}",
        "x0",
        factor_name=nombre_correcto,
        factor_type="loop_correct",
        variables=(f"x{len(trayectoria_real) - 1}", "x0"),
        measurement=crear_medicion_cierre_correcto(trayectoria_real),
        covariance=cov_correcto.copy(),
        information=calcular_matriz_informacion(cov_correcto),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER},
        is_false=False,
    )
    factor_order.append(nombre_correcto)

    nombre_falso = None
    if incluir_factor_falso:
        cov_falso = crear_covarianza_diagonal(SIGMAS_LOOP_FALSO)
        nombre_falso = (
            f"loop_{INDICE_FALSO_ORIGEN}_{INDICE_FALSO_DESTINO}_falso"
        )
        graph.add_edge(
            f"x{INDICE_FALSO_ORIGEN}",
            f"x{INDICE_FALSO_DESTINO}",
            factor_name=nombre_falso,
            factor_type="loop_false",
            variables=(
                f"x{INDICE_FALSO_ORIGEN}",
                f"x{INDICE_FALSO_DESTINO}",
            ),
            measurement=crear_medicion_cierre_falso(),
            covariance=cov_falso.copy(),
            information=calcular_matriz_informacion(cov_falso),
            robust_kernel={"type": "huber", "delta": DELTA_HUBER},
            is_false=True,
        )
        factor_order.append(nombre_falso)

    graph.graph.update(
        {
            "name": "pose_graph_funciones_robustas",
            "variable_order": variable_order,
            "factor_order": factor_order,
            "correct_loop_factor_name": nombre_correcto,
            "false_loop_factor_name": nombre_falso,
            "state_dimension": 3 * len(variable_order),
            "description": "Pose graph con cierre correcto y cierre falso",
        }
    )
    return graph
```

#### Extracción del estado del grafo

Extrae las poses en el orden global del estado.

```python
def obtener_estimaciones(graph, atributo="estimate"):
    """Extrae las poses en el orden global del estado."""

    return np.asarray(
        [
            validar_pose(graph.nodes[nombre][atributo], nombre)
            for nombre in graph.graph["variable_order"]
        ],
        dtype=float,
    )
```

#### Actualización de las estimaciones

Copia una trayectoria al atributo estimate de cada nodo.

```python
def actualizar_estimaciones_grafo(graph, poses):
    """Copia una trayectoria al atributo estimate de cada nodo."""

    poses = validar_trayectoria(poses, "poses")
    if len(poses) != len(graph.graph["variable_order"]):
        raise ValueError("El número de poses no coincide con el grafo.")
    for nombre, pose in zip(graph.graph["variable_order"], poses):
        graph.nodes[nombre]["estimate"] = pose.copy()
```

#### Recuperación de un factor

Recupera un factor por su nombre estable.

```python
def obtener_factor(graph, factor_name):
    """Recupera un factor por su nombre estable."""

    if factor_name == "prior_x0":
        return dict(graph.graph["prior"])

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("factor_name") == factor_name:
            factor = dict(datos)
            factor["origin"] = origen
            factor["target"] = destino
            return factor

    raise KeyError(f"No existe el factor {factor_name!r}.")
```

### 6.7.45.4. Pérdidas, influencias y pesos


Se comparan cinco modelos:

```text
mínimos cuadrados

Huber

Cauchy

Tukey

Geman-McClure
```

Para cada uno se calculan pérdida, influencia y peso.

#### Norma de Mahalanobis

Calcula sqrt(eᵀ Ω e).

```python
def calcular_norma_mahalanobis(residuo, informacion):
    """Calcula sqrt(eᵀ Ω e)."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    if residuo.shape != (3,):
        raise ValueError("El residuo debe tener tres componentes.")
    if informacion.shape != (3, 3):
        raise ValueError("La información debe tener forma 3x3.")
    valor = float(residuo.T @ informacion @ residuo)
    return float(np.sqrt(max(valor, 0.0)))
```

#### Pérdida cuadrática

Calcula ρ(r)=r²/2.

```python
def calcular_perdida_cuadratica(r):
    """Calcula ρ(r)=r²/2."""

    r = np.asarray(r, dtype=float)
    return 0.5 * r**2
```

#### Influencia cuadrática

Calcula ψ(r)=r para mínimos cuadrados.

```python
def calcular_influencia_cuadratica(r):
    """Calcula ψ(r)=r para mínimos cuadrados."""

    return np.asarray(r, dtype=float)
```

#### Peso cuadrático

Devuelve peso unitario para mínimos cuadrados.

```python
def calcular_peso_cuadratico(r):
    """Devuelve peso unitario para mínimos cuadrados."""

    return np.ones_like(np.asarray(r, dtype=float), dtype=float)
```

#### Pérdida de Huber

Calcula la pérdida de Huber sobre una norma no negativa.

```python
def calcular_perdida_huber(r, delta=DELTA_HUBER):
    """Calcula la pérdida de Huber sobre una norma no negativa."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    if delta <= 0.0 or not np.isfinite(delta):
        raise ValueError("delta debe ser positivo y finito.")
    absoluto = np.abs(r)
    return np.where(
        absoluto <= delta,
        0.5 * absoluto**2,
        delta * (absoluto - 0.5 * delta),
    )
```

#### Influencia de Huber

Calcula la influencia limitada de Huber.

```python
def calcular_influencia_huber(r, delta=DELTA_HUBER):
    """Calcula la influencia limitada de Huber."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    absoluto = np.abs(r)
    return np.where(absoluto <= delta, r, delta * np.sign(r))
```

#### Peso IRLS de Huber

Calcula el peso IRLS de Huber.

```python
def calcular_peso_huber(r, delta=DELTA_HUBER):
    """Calcula el peso IRLS de Huber."""

    r = np.asarray(r, dtype=float)
    delta = float(delta)
    absoluto = np.abs(r)
    peso = np.ones_like(absoluto, dtype=float)
    mascara = absoluto > delta
    peso[mascara] = delta / absoluto[mascara]
    return peso
```

#### Pérdida de Cauchy

Calcula la pérdida de Cauchy.

```python
def calcular_perdida_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return 0.5 * escala**2 * np.log1p((r / escala) ** 2)
```

#### Influencia de Cauchy

Calcula la influencia de Cauchy.

```python
def calcular_influencia_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula la influencia de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return r / (1.0 + (r / escala) ** 2)
```

#### Peso de Cauchy

Calcula el peso de Cauchy.

```python
def calcular_peso_cauchy(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Cauchy."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    return 1.0 / (1.0 + (r / escala) ** 2)
```

#### Pérdida de Tukey

Calcula la pérdida biweight de Tukey.

```python
def calcular_perdida_tukey(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida biweight de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.full_like(r, escala**2 / 6.0, dtype=float)
    resultado[dentro] = (escala**2 / 6.0) * (
        1.0 - (1.0 - u[dentro] ** 2) ** 3
    )
    return resultado
```

#### Influencia de Tukey

Calcula la influencia redescendente de Tukey.

```python
def calcular_influencia_tukey(r, escala=ESCALA_KERNEL):
    """Calcula la influencia redescendente de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.zeros_like(r, dtype=float)
    resultado[dentro] = r[dentro] * (1.0 - u[dentro] ** 2) ** 2
    return resultado
```

#### Peso de Tukey

Calcula el peso de Tukey.

```python
def calcular_peso_tukey(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Tukey."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u = r / escala
    dentro = np.abs(u) <= 1.0
    resultado = np.zeros_like(r, dtype=float)
    resultado[dentro] = (1.0 - u[dentro] ** 2) ** 2
    return resultado
```

#### Pérdida de Geman-McClure

Calcula la pérdida de Geman-McClure.

```python
def calcular_perdida_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula la pérdida de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return 0.5 * r**2 / (1.0 + u2)
```

#### Influencia de Geman-McClure

Calcula la influencia de Geman-McClure.

```python
def calcular_influencia_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula la influencia de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return r / (1.0 + u2) ** 2
```

#### Peso de Geman-McClure

Calcula el peso de Geman-McClure.

```python
def calcular_peso_geman_mcclure(r, escala=ESCALA_KERNEL):
    """Calcula el peso de Geman-McClure."""

    r = np.asarray(r, dtype=float)
    escala = float(escala)
    u2 = (r / escala) ** 2
    return 1.0 / (1.0 + u2) ** 2
```

#### Curvas comparativas de los kernels

Evalúa pérdida, influencia y peso para cinco kernels.

```python
def crear_curvas_kernels(maximo=18.0, numero=361):
    """Evalúa pérdida, influencia y peso para cinco kernels."""

    r = np.linspace(0.0, float(maximo), int(numero), dtype=float)
    curvas = {
        "least_squares": {
            "loss": calcular_perdida_cuadratica(r),
            "influence": calcular_influencia_cuadratica(r),
            "weight": calcular_peso_cuadratico(r),
        },
        "huber": {
            "loss": calcular_perdida_huber(r),
            "influence": calcular_influencia_huber(r),
            "weight": calcular_peso_huber(r),
        },
        "cauchy": {
            "loss": calcular_perdida_cauchy(r),
            "influence": calcular_influencia_cauchy(r),
            "weight": calcular_peso_cauchy(r),
        },
        "tukey": {
            "loss": calcular_perdida_tukey(r),
            "influence": calcular_influencia_tukey(r),
            "weight": calcular_peso_tukey(r),
        },
        "geman_mcclure": {
            "loss": calcular_perdida_geman_mcclure(r),
            "influence": calcular_influencia_geman_mcclure(r),
            "weight": calcular_peso_geman_mcclure(r),
        },
    }
    return {
        "r": r,
        "curves": curvas,
        "delta_huber": DELTA_HUBER,
        "scale": ESCALA_KERNEL,
    }
```

### 6.7.45.5. Residuos, jacobianos y sistema global


El sistema global se construye mediante:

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

En modo robusto:

```math
\Omega_{i,\mathrm{ef}}
=
w_i\Omega_i
```

#### Residuo del prior

Calcula el error geométrico de un prior.

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el error geométrico de un prior."""

    return calcular_movimiento_relativo(medicion, pose)
```

#### Predicción pose-pose

Predice la medición relativa entre dos poses.

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Predice la medición relativa entre dos poses."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

#### Residuo de una restricción relativa

Calcula z⁻¹ ⊕ (xᵢ⁻¹ ⊕ xⱼ).

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z⁻¹ ⊕ (xᵢ⁻¹ ⊕ xⱼ)."""

    prediccion = calcular_prediccion_relativa(pose_origen, pose_destino)
    return calcular_movimiento_relativo(medicion, prediccion)
```

#### Residuo de cualquier factor

Calcula el residuo de un prior, odometría o cierre.

```python
def calcular_residuo_factor(graph, factor_name, poses):
    """Calcula el residuo de un prior, odometría o cierre."""

    poses = validar_trayectoria(poses, "poses")
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    factor = obtener_factor(graph, factor_name)

    if factor["factor_type"] == "prior":
        nombre = factor["variables"][0]
        return calcular_residuo_prior(
            poses[indices[nombre]],
            factor["measurement"],
        )

    origen, destino = factor["variables"]
    return calcular_residuo_relativo(
        poses[indices[origen]],
        poses[indices[destino]],
        factor["measurement"],
    )
```

#### Jacobianos locales numéricos

Calcula bloques jacobianos mediante diferencias centrales.

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    poses,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula bloques jacobianos mediante diferencias centrales."""

    poses = validar_trayectoria(poses, "poses")
    epsilon = float(epsilon)
    if epsilon <= 0.0 or not np.isfinite(epsilon):
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }
    bloques = {}

    for nombre in factor["variables"]:
        indice_pose = indices[nombre]
        bloque = np.zeros((3, 3), dtype=float)

        for componente in range(3):
            delta = np.zeros(3, dtype=float)
            delta[componente] = epsilon

            poses_mas = poses.copy()
            poses_menos = poses.copy()
            poses_mas[indice_pose] = aplicar_incremento_local(
                poses[indice_pose],
                delta,
            )
            poses_menos[indice_pose] = aplicar_incremento_local(
                poses[indice_pose],
                -delta,
            )

            residuo_mas = calcular_residuo_factor(
                graph,
                factor_name,
                poses_mas,
            )
            residuo_menos = calcular_residuo_factor(
                graph,
                factor_name,
                poses_menos,
            )
            diferencia = residuo_mas - residuo_menos
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

#### Peso efectivo de un factor

Calcula el peso efectivo de un factor para el modo solicitado.

```python
def calcular_peso_factor(factor, residuo, modo):
    """Calcula el peso efectivo de un factor para el modo solicitado."""

    if modo == "quadratic":
        return 1.0
    if modo != "huber":
        raise ValueError(f"Modo de optimización desconocido: {modo!r}")

    kernel = factor.get("robust_kernel")
    if not kernel or kernel.get("type") != "huber":
        return 1.0

    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    return float(calcular_peso_huber(np.array([norma]), kernel["delta"])[0])
```

#### Coste de un factor

Calcula el coste cuadrático o robusto de un factor.

```python
def calcular_coste_factor(factor, residuo, modo):
    """Calcula el coste cuadrático o robusto de un factor."""

    norma = calcular_norma_mahalanobis(residuo, factor["information"])
    if modo == "quadratic":
        return float(calcular_perdida_cuadratica(np.array([norma]))[0])
    if modo == "huber":
        kernel = factor.get("robust_kernel")
        if kernel and kernel.get("type") == "huber":
            return float(
                calcular_perdida_huber(
                    np.array([norma]),
                    kernel["delta"],
                )[0]
            )
        return float(calcular_perdida_cuadratica(np.array([norma]))[0])
    raise ValueError(f"Modo de optimización desconocido: {modo!r}")
```

#### Ensamblaje de residuo, Jacobiano, Hessiana y gradiente

Ensambla residuo, J, Ω efectiva, Hessiana, gradiente y costes.

```python
def ensamblar_sistema(
    graph,
    poses,
    modo="quadratic",
    incluir_prior=True,
):
    """Ensambla residuo, J, Ω efectiva, Hessiana, gradiente y costes."""

    poses = validar_trayectoria(poses, "poses")
    factores = list(graph.graph["factor_order"])
    if incluir_prior:
        factores = ["prior_x0"] + factores

    numero_filas = 3 * len(factores)
    numero_columnas = 3 * len(graph.graph["variable_order"])
    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion_efectiva = np.zeros((numero_filas, numero_filas), dtype=float)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(graph.graph["variable_order"])
    }

    factor_slices = {}
    weights = {}
    mahalanobis = {}
    factor_costs = {}
    cost_by_type = {
        "prior": 0.0,
        "odometry": 0.0,
        "loop_correct": 0.0,
        "loop_false": 0.0,
    }

    for indice_factor, factor_name in enumerate(factores):
        filas = slice(3 * indice_factor, 3 * indice_factor + 3)
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, poses)
        residual[filas] = residuo

        peso = calcular_peso_factor(factor, residuo, modo)
        coste = calcular_coste_factor(factor, residuo, modo)
        norma = calcular_norma_mahalanobis(residuo, factor["information"])

        informacion_efectiva[filas, filas] = peso * factor["information"]
        weights[factor_name] = peso
        mahalanobis[factor_name] = norma
        factor_costs[factor_name] = coste
        cost_by_type[factor["factor_type"]] += coste

        bloques = calcular_jacobianos_locales_numericos(
            graph,
            factor_name,
            poses,
        )
        for variable, bloque in bloques.items():
            columna = 3 * indices[variable]
            jacobiano[filas, columna : columna + 3] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion_efectiva @ jacobiano
    gradiente = jacobiano.T @ informacion_efectiva @ residual
    coste_total = float(sum(factor_costs.values()))

    return {
        "mode": modo,
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion_efectiva,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste_total,
        "cost_by_type": cost_by_type,
        "factor_costs": factor_costs,
        "weights": weights,
        "mahalanobis": mahalanobis,
    }
```

#### Actualización del estado completo

Aplica un vector de incrementos locales a todas las poses.

```python
def aplicar_incremento_estado(poses, incremento):
    """Aplica un vector de incrementos locales a todas las poses."""

    poses = validar_trayectoria(poses, "poses")
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (3 * len(poses),):
        raise ValueError("La dimensión del incremento no coincide con el estado.")
    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe ser finito.")

    resultado = []
    for indice, pose in enumerate(poses):
        delta = incremento[3 * indice : 3 * indice + 3]
        resultado.append(aplicar_incremento_local(pose, delta))
    return validar_trayectoria(np.asarray(resultado), "poses actualizadas")
```

### 6.7.45.6. Métricas, análisis y optimización


La optimización utiliza Levenberg-Marquardt.

Cada paso candidato se acepta únicamente si disminuye el objetivo correspondiente al modo seleccionado.

#### Métricas de trayectoria

Calcula errores de posición y orientación respecto a la referencia.

```python
def calcular_metricas_trayectoria(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación respecto a la referencia."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2],
        axis=1,
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2],
                trayectoria[:, 2],
            )
        ],
        dtype=float,
    )

    return {
        "position_errors": errores_posicion,
        "orientation_errors": errores_angulo,
        "position_rmse": float(np.sqrt(np.mean(errores_posicion**2))),
        "position_mae": float(np.mean(errores_posicion)),
        "position_max": float(np.max(errores_posicion)),
        "orientation_rmse_deg": float(
            np.rad2deg(np.sqrt(np.mean(errores_angulo**2)))
        ),
        "orientation_max_deg": float(
            np.rad2deg(np.max(np.abs(errores_angulo)))
        ),
    }
```

#### Análisis individual de un factor

Resume residuo, Mahalanobis, peso y coste de un factor.

```python
def analizar_factor(graph, poses, factor_name, modo):
    """Resume residuo, Mahalanobis, peso y coste de un factor."""

    factor = obtener_factor(graph, factor_name)
    residuo = calcular_residuo_factor(graph, factor_name, poses)
    return {
        "residual": residuo,
        "translation": float(np.linalg.norm(residuo[:2])),
        "orientation_deg": float(np.rad2deg(abs(residuo[2]))),
        "mahalanobis": calcular_norma_mahalanobis(
            residuo,
            factor["information"],
        ),
        "weight": calcular_peso_factor(factor, residuo, modo),
        "cost": calcular_coste_factor(factor, residuo, modo),
    }
```

#### Resolución del incremento de Levenberg-Marquardt

Resuelve el sistema amortiguado de Levenberg-Marquardt.

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)

    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene dimensión incorrecta.")
    if damping <= 0.0 or not np.isfinite(damping):
        raise ValueError("El damping debe ser positivo y finito.")

    diagonal = np.maximum(np.diag(hessiana), 1.0)
    sistema = hessiana + damping * np.diag(diagonal)

    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError:
        incremento = np.linalg.lstsq(sistema, -gradiente, rcond=None)[0]

    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento calculado no es finito.")
    return incremento
```

#### Optimización del pose graph

Optimiza el mismo grafo con coste cuadrático o Huber mediante IRLS.

```python
def optimizar_pose_graph(
    graph,
    poses_iniciales,
    trayectoria_real,
    modo="quadratic",
    max_iteraciones=MAX_ITERACIONES,
):
    """Optimiza el mismo grafo con coste cuadrático o Huber mediante IRLS."""

    poses = validar_trayectoria(poses_iniciales, "poses iniciales")
    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    damping = LAMBDA_INICIAL
    history = []
    converged = False
    false_name = graph.graph.get("false_loop_factor_name")
    correct_name = graph.graph.get("correct_loop_factor_name")

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, poses, modo=modo)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(14):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(poses, incremento)
            sistema_candidato = ensamblar_sistema(
                graph,
                candidato,
                modo=modo,
            )

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "poses_before": poses.copy(),
                "poses_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": sistema_candidato["cost"],
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": sistema_candidato["cost"] < coste_antes,
                "weights_before": dict(sistema["weights"]),
                "mahalanobis_before": dict(sistema["mahalanobis"]),
            }

            if sistema_candidato["cost"] < coste_antes:
                poses = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, poses, modo=modo)
        metricas = calcular_metricas_trayectoria(trayectoria_real, poses)
        pesos_correctos = [
            peso
            for nombre, peso in sistema_despues["weights"].items()
            if nombre != false_name
        ]
        reducidos = sum(
            peso < 0.999999
            for peso in sistema_despues["weights"].values()
        )

        mejor_intento.update(
            {
                "poses_after": poses.copy(),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "rmse_after": metricas["position_rmse"],
                "angle_rmse_after_deg": metricas["orientation_rmse_deg"],
                "weights_after": dict(sistema_despues["weights"]),
                "mahalanobis_after": dict(sistema_despues["mahalanobis"]),
                "false_weight_after": (
                    sistema_despues["weights"].get(false_name)
                    if false_name is not None
                    else None
                ),
                "false_mahalanobis_after": (
                    sistema_despues["mahalanobis"].get(false_name)
                    if false_name is not None
                    else None
                ),
                "correct_loop_weight_after": sistema_despues["weights"].get(
                    correct_name,
                    1.0,
                ),
                "minimum_weight_after": float(
                    min(sistema_despues["weights"].values())
                ),
                "mean_inlier_weight_after": float(np.mean(pesos_correctos)),
                "reduced_factor_count_after": int(reducidos),
            }
        )
        history.append(mejor_intento)

        if not aceptado:
            break

        mejora_relativa = (
            coste_antes - sistema_despues["cost"]
        ) / max(coste_antes, 1.0)

        if mejor_intento["step_norm"] < TOLERANCIA_INCREMENTO:
            converged = True
            break
        if mejora_relativa < TOLERANCIA_COSTE_RELATIVO:
            converged = True
            break

    return {
        "mode": modo,
        "initial_poses": validar_trayectoria(poses_iniciales),
        "optimized_poses": poses,
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, poses, modo=modo),
    }
```

#### Construcción del resultado completo

Compara referencia limpia, mínimos cuadrados y Huber.

```python
def crear_resultado_funciones_robustas():
    """Compara referencia limpia, mínimos cuadrados y Huber."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )

    graph_clean = crear_pose_graph_robusto(
        trayectoria_real,
        odometria["measured"],
        trayectoria_inicial,
        incluir_factor_falso=False,
    )
    graph_full = crear_pose_graph_robusto(
        trayectoria_real,
        odometria["measured"],
        trayectoria_inicial,
        incluir_factor_falso=True,
    )

    optimizacion_limpia = optimizar_pose_graph(
        graph_clean,
        trayectoria_inicial,
        trayectoria_real,
        modo="quadratic",
    )
    optimizacion_cuadratica = optimizar_pose_graph(
        graph_full,
        trayectoria_inicial,
        trayectoria_real,
        modo="quadratic",
    )
    optimizacion_robusta = optimizar_pose_graph(
        graph_full,
        trayectoria_inicial,
        trayectoria_real,
        modo="huber",
    )

    trayectoria_limpia = optimizacion_limpia["optimized_poses"]
    trayectoria_cuadratica = optimizacion_cuadratica["optimized_poses"]
    trayectoria_robusta = optimizacion_robusta["optimized_poses"]

    false_name = graph_full.graph["false_loop_factor_name"]
    correct_name = graph_full.graph["correct_loop_factor_name"]

    resultado = {
        "true_trajectory": trayectoria_real,
        "initial_trajectory": trayectoria_inicial,
        "clean_trajectory": trayectoria_limpia,
        "quadratic_trajectory": trayectoria_cuadratica,
        "robust_trajectory": trayectoria_robusta,
        "odometry": odometria,
        "graph_clean": graph_clean,
        "graph": graph_full,
        "correct_loop_factor_name": correct_name,
        "false_loop_factor_name": false_name,
        "clean_optimization": optimizacion_limpia,
        "quadratic_optimization": optimizacion_cuadratica,
        "robust_optimization": optimizacion_robusta,
        "initial_quadratic_system": ensamblar_sistema(
            graph_full,
            trayectoria_inicial,
            modo="quadratic",
        ),
        "initial_robust_system": ensamblar_sistema(
            graph_full,
            trayectoria_inicial,
            modo="huber",
        ),
        "final_quadratic_system": optimizacion_cuadratica["final_system"],
        "final_robust_system": optimizacion_robusta["final_system"],
        "initial_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_inicial,
        ),
        "clean_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_limpia,
        ),
        "quadratic_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_cuadratica,
        ),
        "robust_metrics": calcular_metricas_trayectoria(
            trayectoria_real,
            trayectoria_robusta,
        ),
        "false_factor": {
            "initial_quadratic": analizar_factor(
                graph_full,
                trayectoria_inicial,
                false_name,
                "quadratic",
            ),
            "initial_robust": analizar_factor(
                graph_full,
                trayectoria_inicial,
                false_name,
                "huber",
            ),
            "final_quadratic": analizar_factor(
                graph_full,
                trayectoria_cuadratica,
                false_name,
                "quadratic",
            ),
            "final_robust": analizar_factor(
                graph_full,
                trayectoria_robusta,
                false_name,
                "huber",
            ),
        },
        "correct_factor": {
            "final_quadratic": analizar_factor(
                graph_full,
                trayectoria_cuadratica,
                correct_name,
                "quadratic",
            ),
            "final_robust": analizar_factor(
                graph_full,
                trayectoria_robusta,
                correct_name,
                "huber",
            ),
        },
        "kernel_curves": crear_curvas_kernels(),
        "parameters": {
            "delta_huber": DELTA_HUBER,
            "kernel_scale": ESCALA_KERNEL,
            "false_origin": INDICE_FALSO_ORIGEN,
            "false_target": INDICE_FALSO_DESTINO,
        },
    }
    return resultado
```

### 6.7.45.7. Validaciones finales


Las comprobaciones verifican continuidad de Huber, estructura del grafo, dimensiones del sistema, simetría de la Hessiana, convergencia y ventaja de la solución robusta.

#### Validación de los kernels

Comprueba continuidad, positividad y comportamiento de los kernels.

```python
def validar_kernels(resultado):
    """Comprueba continuidad, positividad y comportamiento de los kernels."""

    curvas = resultado["kernel_curves"]
    r = curvas["r"]
    if r.ndim != 1 or len(r) < 100:
        raise AssertionError("El dominio de las curvas es insuficiente.")

    for nombre, datos in curvas["curves"].items():
        for clave in ("loss", "influence", "weight"):
            valores = np.asarray(datos[clave], dtype=float)
            if valores.shape != r.shape or not np.all(np.isfinite(valores)):
                raise AssertionError(f"Curva inválida: {nombre}/{clave}.")
        if np.any(datos["loss"] < -1e-12):
            raise AssertionError("Las pérdidas no pueden ser negativas.")
        if np.any(datos["weight"] < -1e-12):
            raise AssertionError("Los pesos no pueden ser negativos.")

    delta = DELTA_HUBER
    epsilon = 1e-8
    izquierda = float(calcular_perdida_huber(np.array([delta - epsilon]))[0])
    derecha = float(calcular_perdida_huber(np.array([delta + epsilon]))[0])
    if abs(izquierda - derecha) > 1e-6:
        raise AssertionError("La pérdida de Huber no es continua.")

    influencia_izquierda = float(
        calcular_influencia_huber(np.array([delta - epsilon]))[0]
    )
    influencia_derecha = float(
        calcular_influencia_huber(np.array([delta + epsilon]))[0]
    )
    if abs(influencia_izquierda - influencia_derecha) > 1e-6:
        raise AssertionError("La influencia de Huber no es continua.")

    if not np.isclose(
        calcular_peso_huber(np.array([0.5 * delta]))[0],
        1.0,
        atol=1e-12,
    ):
        raise AssertionError("Huber debe conservar peso uno bajo el umbral.")
    if not calcular_peso_huber(np.array([4.0 * delta]))[0] < 1.0:
        raise AssertionError("Huber debe reducir pesos sobre el umbral.")
```

#### Validación del pose graph

Comprueba nodos, factores, conectividad y falso cierre.

```python
def validar_grafo(resultado):
    """Comprueba nodos, factores, conectividad y falso cierre."""

    graph = resultado["graph"]
    if graph.number_of_nodes() != NUMERO_POSES:
        raise AssertionError("Número de poses incorrecto.")
    if not nx.is_connected(graph):
        raise AssertionError("El pose graph debe ser conexo.")
    if graph.graph["false_loop_factor_name"] is None:
        raise AssertionError("Debe existir una arista falsa.")
    false_factor = obtener_factor(graph, graph.graph["false_loop_factor_name"])
    if not false_factor.get("is_false", False):
        raise AssertionError("La arista falsa debe estar identificada.")
    if "prior" not in graph.graph:
        raise AssertionError("El grafo debe contener un prior.")
```

#### Validación de los sistemas lineales

Comprueba dimensiones, simetría y construcción de H y g.

```python
def validar_sistemas(resultado):
    """Comprueba dimensiones, simetría y construcción de H y g."""

    dimension = 3 * NUMERO_POSES
    for clave in (
        "initial_quadratic_system",
        "initial_robust_system",
        "final_quadratic_system",
        "final_robust_system",
    ):
        sistema = resultado[clave]
        h = sistema["hessian"]
        j = sistema["jacobian"]
        omega = sistema["information"]
        e = sistema["residual"]
        if h.shape != (dimension, dimension):
            raise AssertionError("Dimensión de Hessiana incorrecta.")
        if j.shape[1] != dimension:
            raise AssertionError("Dimensión de Jacobiano incorrecta.")
        if not np.allclose(h, h.T, atol=1e-8):
            raise AssertionError("La Hessiana debe ser simétrica.")
        if not np.allclose(h, j.T @ omega @ j, atol=1e-7):
            raise AssertionError("Debe cumplirse H=JᵀΩJ.")
        if not np.allclose(
            sistema["gradient"],
            j.T @ omega @ e,
            atol=1e-7,
        ):
            raise AssertionError("Debe cumplirse g=JᵀΩe.")
        if sistema["cost"] < 0.0 or not np.isfinite(sistema["cost"]):
            raise AssertionError("El coste debe ser no negativo y finito.")
```

#### Validación de las optimizaciones

Comprueba convergencia y ventaja de la solución robusta.

```python
def validar_optimizaciones(resultado):
    """Comprueba convergencia y ventaja de la solución robusta."""

    quadratic = resultado["quadratic_optimization"]
    robust = resultado["robust_optimization"]
    clean = resultado["clean_optimization"]

    for optimizacion in (clean, quadratic, robust):
        if not optimizacion["history"]:
            raise AssertionError("Cada optimización debe producir historial.")
        costes = [entrada["cost_after"] for entrada in optimizacion["history"]]
        if any(
            siguiente > anterior + 1e-9
            for anterior, siguiente in zip(costes[:-1], costes[1:])
        ):
            raise AssertionError("Los costes aceptados no deben aumentar.")

    rmse_q = resultado["quadratic_metrics"]["position_rmse"]
    rmse_r = resultado["robust_metrics"]["position_rmse"]
    rmse_clean = resultado["clean_metrics"]["position_rmse"]
    if not rmse_r < rmse_q:
        raise AssertionError("La solución robusta debe mejorar el RMSE.")
    if not abs(rmse_r - rmse_clean) < abs(rmse_q - rmse_clean):
        raise AssertionError("La solución robusta debe acercarse a la referencia limpia.")

    peso_falso = resultado["false_factor"]["final_robust"]["weight"]
    peso_correcto = resultado["correct_factor"]["final_robust"]["weight"]
    if not 0.0 < peso_falso < 0.5:
        raise AssertionError("El falso factor debe quedar fuertemente atenuado.")
    if not peso_correcto > 0.9:
        raise AssertionError("El cierre correcto debe conservar peso alto.")
```

#### Validación y resumen final

Ejecuta todas las comprobaciones y devuelve un resumen.

```python
def validar_resultados(resultado, estados):
    """Ejecuta todas las comprobaciones y devuelve un resumen."""

    validar_kernels(resultado)
    validar_grafo(resultado)
    validar_sistemas(resultado)
    validar_optimizaciones(resultado)

    if len(estados) < 70:
        raise AssertionError("Se requieren suficientes estados didácticos.")

    false_initial = resultado["false_factor"]["initial_robust"]
    false_final = resultado["false_factor"]["final_robust"]

    return {
        "pose_count": NUMERO_POSES,
        "odometry_count": NUMERO_POSES - 1,
        "factor_count": 1 + len(resultado["graph"].graph["factor_order"]),
        "state_dimension": 3 * NUMERO_POSES,
        "state_count": len(estados),
        "clean_iterations": resultado["clean_optimization"]["iterations"],
        "quadratic_iterations": resultado["quadratic_optimization"]["iterations"],
        "robust_iterations": resultado["robust_optimization"]["iterations"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "clean_rmse": resultado["clean_metrics"]["position_rmse"],
        "quadratic_rmse": resultado["quadratic_metrics"]["position_rmse"],
        "robust_rmse": resultado["robust_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "quadratic_angle_rmse_deg": resultado["quadratic_metrics"]["orientation_rmse_deg"],
        "robust_angle_rmse_deg": resultado["robust_metrics"]["orientation_rmse_deg"],
        "initial_false_mahalanobis": false_initial["mahalanobis"],
        "final_false_mahalanobis": false_final["mahalanobis"],
        "initial_false_weight": false_initial["weight"],
        "final_false_weight": false_final["weight"],
        "final_correct_weight": resultado["correct_factor"]["final_robust"]["weight"],
        "initial_quadratic_cost": resultado["initial_quadratic_system"]["cost"],
        "final_quadratic_cost": resultado["final_quadratic_system"]["cost"],
        "initial_robust_cost": resultado["initial_robust_system"]["cost"],
        "final_robust_cost": resultado["final_robust_system"]["cost"],
        "jacobian_shape": resultado["final_robust_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_robust_system"]["hessian"].shape,
        "quadratic_converged": resultado["quadratic_optimization"]["converged"],
        "robust_converged": resultado["robust_optimization"]["converged"],
    }
```

---

### Resultados calculados

#### Estructura del pose graph

| Magnitud | Resultado |
|---|---:|
| Poses | `16` |
| Aristas del grafo | `17` |
| Factores totales | `18` |
| Factores de odometría | `15` |
| Dimensión del estado | `48` |
| Filas del residuo | `54` |
| Forma del Jacobiano | `(54, 48)` |
| Forma de la Hessiana | `(48, 48)` |

#### Factores del grafo

| Factor | Tipo | Variables | Medición | Kernel | Falso |
|---|---|---|---|---|:---:|
| `prior_x0` | `prior` | `x0` | `(0.000000, 0.000000, 90.000000°)` | ninguno | `no` |
| `odom_0_1` | `odometry` | `x0, x1` | `(1.107456, 0.496871, 41.969332°)` | ninguno | `no` |
| `odom_1_2` | `odometry` | `x1, x2` | `(1.641430, 0.341396, 19.837860°)` | ninguno | `no` |
| `odom_2_3` | `odometry` | `x2, x3` | `(1.998938, 0.220521, 11.792831°)` | ninguno | `no` |
| `odom_3_4` | `odometry` | `x3, x4` | `(1.984569, 0.203735, 12.491452°)` | ninguno | `no` |
| `odom_4_5` | `odometry` | `x4, x5` | `(1.683307, 0.256162, 19.628910°)` | ninguno | `no` |
| `odom_5_6` | `odometry` | `x5, x6` | `(1.362026, 0.332113, 29.061266°)` | ninguno | `no` |
| `odom_6_7` | `odometry` | `x6, x7` | `(1.301781, 0.338025, 27.446612°)` | ninguno | `no` |
| `odom_7_8` | `odometry` | `x7, x8` | `(1.405659, 0.265374, 20.158886°)` | ninguno | `no` |
| `odom_8_9` | `odometry` | `x8, x9` | `(1.407663, 0.245076, 20.166321°)` | ninguno | `no` |
| `odom_9_10` | `odometry` | `x9, x10` | `(1.304799, 0.309230, 27.466566°)` | ninguno | `no` |
| `odom_10_11` | `odometry` | `x10, x11` | `(1.343508, 0.378456, 29.087430°)` | ninguno | `no` |
| `odom_11_12` | `odometry` | `x11, x12` | `(1.660821, 0.328140, 19.653011°)` | ninguno | `no` |
| `odom_12_13` | `odometry` | `x12, x13` | `(1.970069, 0.231376, 12.505869°)` | ninguno | `no` |
| `odom_13_14` | `odometry` | `x13, x14` | `(1.992164, 0.192636, 11.793005°)` | ninguno | `no` |
| `odom_14_15` | `odometry` | `x14, x15` | `(1.653008, 0.237067, 19.823737°)` | ninguno | `no` |
| `loop_15_0_correcto` | `loop_correct` | `x15, x0` | `(1.145490, 0.364293, 41.815369°)` | huber($\delta=1.0$) | `no` |
| `loop_3_11_falso` | `loop_false` | `x3, x11` | `(0.180000, -0.120000, 1.500000°)` | huber($\delta=1.0$) | `sí` |

El prior y la odometría no utilizan kernel robusto.

Los dos cierres almacenan la configuración de Huber, aunque el modo cuadrático ignora ese kernel y fija todos los pesos en uno.

#### Covarianzas

| Factor | $\sigma_x$ | $\sigma_y$ | $\sigma_\theta$ |
|---|---:|---:|---:|
| Prior | `0.015000 m` | `0.015000 m` | `0.300000°` |
| Odometría | `0.085000 m` | `0.075000 m` | `1.800000°` |
| Cierre correcto | `0.045000 m` | `0.045000 m` | `0.750000°` |
| Cierre falso | `0.040000 m` | `0.040000 m` | `0.650000°` |

#### Comparación de las cuatro trayectorias

| Trayectoria | RMSE posición | MAE posición | Error máximo | RMSE angular | Error angular máximo |
|---|---:|---:|---:|---:|---:|
| Inicial por odometría | `0.186802465 m` | `0.163236767 m` | `0.381886891 m` | `2.611627639°` | `4.518456053°` |
| Referencia limpia | `0.098189293 m` | `0.086181515 m` | `0.144141123 m` | `0.163340137°` | `0.269944704°` |
| Cuadrática con falso factor | `3.343673314 m` | `3.008827789 m` | `5.403127249 m` | `47.639010772°` | `104.300851427°` |
| Huber con falso factor | `0.141491220 m` | `0.128394206 m` | `0.211541166 m` | `1.850300181°` | `4.165013315°` |

La solución cuadrática desplaza y gira gran parte de la trayectoria para reducir el residuo de una única arista falsa.

La solución robusta permanece mucho más próxima a la referencia sin outlier.

#### Costes iniciales y finales

| Sistema | Coste inicial | Coste final | Iteraciones | Convergencia |
|---|---:|---:|---:|:---:|
| Referencia limpia | `64.819073438298` | `0.227295825677` | `5` | `sí` |
| Mínimos cuadrados | `52259.064346393337` | `2760.084637277431` | `30` | `sí` |
| Huber | `333.477952388201` | `319.406539591819` | `9` | `sí` |

Los costes cuadrático y robusto no deben compararse entre sí como si fueran la misma función.

Cada columna representa un objetivo distinto.

#### Coste por tipo de factor

| Sistema | Prior | Odometría | Cierre correcto | Cierre falso |
|---|---:|---:|---:|---:|
| Cuadrático inicial | `0.000000000000` | `0.000000000000` | `64.819073438298` | `52194.245272955042` |
| Cuadrático final | `0.000000000000` | `2601.815000441399` | `54.168948297423` | `104.100688538609` |
| Huber inicial | `0.000000000000` | `0.000000000000` | `10.885874884109` | `322.592077504092` |
| Huber final | `0.000000000000` | `7.829937815250` | `0.165535369555` | `311.411066407014` |

En la solución cuadrática final, el algoritmo reduce el coste del falso cierre a costa de aumentar mucho los residuos de odometría.

En la solución robusta, la odometría y el cierre correcto permanecen coherentes, mientras el falso factor conserva un residuo grande pero recibe un peso muy pequeño.

#### Análisis del cierre falso

| Estado | Modo | Error traslacional | Error angular | Mahalanobis | Peso | Coste |
|---|---|---:|---:|---:|---:|---:|
| Inicial | Cuadrático | `7.051662501 m` | `175.992557116°` | `323.092077504` | `1.000000000000` | `52194.245272955` |
| Inicial | Huber | `7.051662501 m` | `175.992557116°` | `323.092077504` | `0.003095092915` | `322.592077504` |
| Final | Cuadrático | `0.345145252 m` | `7.517218351°` | `14.429184907` | `1.000000000000` | `104.100688539` |
| Final | Huber | `6.738727321 m` | `170.625909572°` | `311.911066407` | `0.003206042067` | `311.411066407` |

En mínimos cuadrados:

```math
w_{\mathrm{falso}}=1
```

En Huber:

```math
w_{\mathrm{falso}}
\approx
0.003206
```

El factor sigue existiendo, pero su información efectiva queda fuertemente reducida.

#### Comparación del cierre correcto

| Modo final | Error traslacional | Error angular | Mahalanobis | Peso | Coste |
|---|---:|---:|---:|---:|---:|
| Cuadrático | `0.466469840 m` | `0.705165290°` | `10.408549207` | `1.000000000000` | `54.168948297` |
| Huber | `0.025857805 m` | `0.022312042°` | `0.575387469` | `1.000000000000` | `0.165535370` |

El cierre correcto conserva peso unitario en la solución robusta:

```math
w_{\mathrm{correcto}}=1
```

#### Pesos finales de todos los factores

| Factor | Tipo | Mahalanobis cuadrático | Peso cuadrático | Mahalanobis robusto | Peso robusto |
|---|---|---:|---:|---:|---:|
| `prior_x0` | `prior` | `0.000000004` | `1.000000000` | `0.000000004` | `1.000000000000` |
| `odom_0_1` | `odometry` | `19.118258670` | `1.000000000` | `1.021855902` | `1.000000000000` |
| `odom_1_2` | `odometry` | `21.901337929` | `1.000000000` | `1.328911925` | `1.000000000000` |
| `odom_2_3` | `odometry` | `27.389425799` | `1.000000000` | `1.973259189` | `1.000000000000` |
| `odom_3_4` | `odometry` | `12.739640216` | `1.000000000` | `0.574253646` | `1.000000000000` |
| `odom_4_5` | `odometry` | `12.383813858` | `1.000000000` | `0.567710810` | `1.000000000000` |
| `odom_5_6` | `odometry` | `11.677903792` | `1.000000000` | `0.525255467` | `1.000000000000` |
| `odom_6_7` | `odometry` | `11.075333363` | `1.000000000` | `0.454808805` | `1.000000000000` |
| `odom_7_8` | `odometry` | `10.883829705` | `1.000000000` | `0.372739151` | `1.000000000000` |
| `odom_8_9` | `odometry` | `11.180605457` | `1.000000000` | `0.298314924` | `1.000000000000` |
| `odom_9_10` | `odometry` | `11.817674575` | `1.000000000` | `0.250402974` | `1.000000000000` |
| `odom_10_11` | `odometry` | `12.467301414` | `1.000000000` | `0.231871845` | `1.000000000000` |
| `odom_11_12` | `odometry` | `28.901463118` | `1.000000000` | `1.831798270` | `1.000000000000` |
| `odom_12_13` | `odometry` | `27.398160832` | `1.000000000` | `1.344412576` | `1.000000000000` |
| `odom_13_14` | `odometry` | `22.722840827` | `1.000000000` | `1.079872745` | `1.000000000000` |
| `odom_14_15` | `odometry` | `19.817749775` | `1.000000000` | `1.071294801` | `1.000000000000` |
| `loop_15_0_correcto` | `loop_correct` | `10.408549207` | `1.000000000` | `0.575387469` | `1.000000000000` |
| `loop_3_11_falso` | `loop_false` | `14.429184907` | `1.000000000` | `311.911066407` | `0.003206042067` |

Solo el cierre falso queda claramente atenuado en el sistema robusto.

Los factores coherentes conservan peso uno.

#### Historial de la optimización limpia

| Iteración | Coste | RMSE posición | RMSE angular | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|
| `1` | `5.095607625893e-01` | `0.097378010 m` | `0.305841301°` | `3.200000000000e-04` | `7.138232545035e-01` |
| `2` | `2.273403866820e-01` | `0.098397804 m` | `0.166212041°` | `1.024000000000e-04` | `1.208756850691e-01` |
| `3` | `2.272958492528e-01` | `0.098196897 m` | `0.163396061°` | `3.276800000000e-05` | `7.457377502945e-03` |
| `4` | `2.272958256779e-01` | `0.098189357 m` | `0.163340589°` | `1.048576000000e-05` | `1.780934223414e-04` |
| `5` | `2.272958256766e-01` | `0.098189293 m` | `0.163340137°` | `3.355443200000e-06` | `1.356465391130e-06` |

#### Historial de mínimos cuadrados con el falso factor

| Iteración | Coste | RMSE posición | RMSE angular | Mahalanobis falso | Peso falso | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `1` | `1.170428187909e+04` | `2.931838581 m` | `45.572115651°` | `119.909667702` | `1.000000000` | `3.200000000000e-04` | `1.194894872166e+01` |
| `2` | `3.078305671991e+03` | `2.883191799 m` | `55.325644936°` | `24.426521276` | `1.000000000` | `1.024000000000e-04` | `9.984742245906e+00` |
| `3` | `2.835614488987e+03` | `2.916031820 m` | `48.632435058°` | `15.354578985` | `1.000000000` | `3.276800000000e-05` | `5.632146769165e+00` |
| `4` | `2.785216598689e+03` | `2.991940942 m` | `49.720820034°` | `14.837894765` | `1.000000000` | `1.048576000000e-05` | `8.788189245949e-01` |
| `5` | `2.770258910606e+03` | `3.182074063 m` | `47.822582037°` | `14.764109243` | `1.000000000` | `3.355443200000e-06` | `1.717825139786e+00` |
| `6` | `2.764278666748e+03` | `3.182797689 m` | `48.455010594°` | `14.541744907` | `1.000000000` | `1.073741824000e-06` | `2.524992679075e-01` |
| `7` | `2.761849939757e+03` | `3.275173816 m` | `47.697840254°` | `14.572931326` | `1.000000000` | `3.435973836800e-07` | `7.186375511351e-01` |
| `8` | `2.760833396858e+03` | `3.274470151 m` | `48.004257828°` | `14.472060712` | `1.000000000` | `1.099511627776e-07` | `1.135704833565e-01` |
| `9` | `2.760404994849e+03` | `3.315460712 m` | `47.667619380°` | `14.489052503` | `1.000000000` | `3.518437208883e-08` | `3.155229240242e-01` |
| `10` | `2.760222398875e+03` | `3.314490959 m` | `47.812483107°` | `14.444576809` | `1.000000000` | `1.125899906843e-08` | `5.505986763286e-02` |
| `11` | `2.760144204418e+03` | `3.332288460 m` | `47.655233132°` | `14.453752006` | `1.000000000` | `3.602879701896e-09` | `1.416386551997e-01` |
| `12` | `2.760110510343e+03` | `3.331490507 m` | `47.723636687°` | `14.434215536` | `1.000000000` | `1.152921504607e-09` | `2.758072851182e-02` |
| `13` | `2.760095930011e+03` | `3.339171469 m` | `47.648392724°` | `14.439151432` | `1.000000000` | `3.689348814742e-10` | `6.453823370326e-02` |
| `14` | `2.760089589667e+03` | `3.338625073 m` | `47.680789087°` | `14.430547048` | `1.000000000` | `1.180591620717e-10` | `1.399342982375e-02` |
| `15` | `2.760086820265e+03` | `3.341938322 m` | `47.644340949°` | `14.433178139` | `1.000000000` | `1.000000000000e-10` | `2.975442020323e-02` |
| `16` | `2.760085604642e+03` | `3.341597094 m` | `47.659730932°` | `14.429371745` | `1.000000000` | `1.000000000000e-10` | `7.121657111626e-03` |
| `17` | `2.760085068380e+03` | `3.343029031 m` | `47.641955832°` | `14.430760989` | `1.000000000` | `1.000000000000e-10` | `1.385568364011e-02` |
| `18` | `2.760084830530e+03` | `3.342827292 m` | `47.649283852°` | `14.429068996` | `1.000000000` | `1.000000000000e-10` | `3.619478699865e-03` |
| `19` | `2.760084724442e+03` | `3.343448068 m` | `47.640579445°` | `14.429796324` | `1.000000000` | `1.000000000000e-10` | `6.509088167272e-03` |
| `20` | `2.760084676839e+03` | `3.343333051 m` | `47.644074636°` | `14.429040570` | `1.000000000` | `1.000000000000e-10` | `1.833861863991e-03` |
| `21` | `2.760084655345e+03` | `3.343603168 m` | `47.639800269°` | `14.429418591` | `1.000000000` | `1.000000000000e-10` | `3.081640853351e-03` |
| `22` | `2.760084645578e+03` | `3.343539272 m` | `47.641468533°` | `14.429079479` | `1.000000000` | `1.000000000000e-10` | `9.253536816211e-04` |
| `23` | `2.760084641110e+03` | `3.343657266 m` | `47.639365529°` | `14.429274709` | `1.000000000` | `1.000000000000e-10` | `1.468703997959e-03` |
| `24` | `2.760084639053e+03` | `3.343622466 m` | `47.640162296°` | `14.429121936` | `1.000000000` | `1.000000000000e-10` | `4.651782072918e-04` |
| `25` | `2.760084638099e+03` | `3.343674209 m` | `47.639125839°` | `14.429222242` | `1.000000000` | `1.000000000000e-10` | `7.042199551791e-04` |
| `26` | `2.760084637655e+03` | `3.343655543 m` | `47.639506444°` | `14.429153133` | `1.000000000` | `1.000000000000e-10` | `2.329868818189e-04` |
| `27` | `2.760084637446e+03` | `3.343678330 m` | `47.638995059°` | `14.429204418` | `1.000000000` | `1.000000000000e-10` | `3.393306470414e-04` |
| `28` | `2.760084637347e+03` | `3.343668438 m` | `47.639176770°` | `14.429173067` | `1.000000000` | `1.000000000000e-10` | `1.162740202375e-04` |
| `29` | `2.760084637300e+03` | `3.343678505 m` | `47.638924091°` | `14.429199183` | `1.000000000` | `1.000000000000e-10` | `1.642866133701e-04` |
| `30` | `2.760084637277e+03` | `3.343673314 m` | `47.639010772°` | `14.429184907` | `1.000000000` | `1.000000000000e-10` | `5.785454023089e-05` |

Todos los pesos permanecen en uno.

El optimizador reduce el Mahalanobis del cierre falso deformando el resto del grafo.

#### Historial de Huber mediante IRLS

| Iteración | Coste robusto | RMSE posición | RMSE angular | Mahalanobis falso | Peso falso | Peso cierre correcto | Factores atenuados | $\lambda$ | Norma del paso |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1` | `3.218016215880e+02` | `0.192478988 m` | `2.198201693°` | `310.228091696` | `0.003223434714` | `0.170794146` | `2` | `3.200000000000e-04` | `7.749306255014e-01` |
| `2` | `3.204769491965e+02` | `0.177398372 m` | `2.029887127°` | `310.398166805` | `0.003221668511` | `0.309450462` | `2` | `1.024000000000e-04` | `2.586795448530e-01` |
| `3` | `3.198561191801e+02` | `0.158587499 m` | `1.941738104°` | `311.123125706` | `0.003214161589` | `0.546860022` | `2` | `3.276800000000e-05` | `1.250338090605e-01` |
| `4` | `3.195174710842e+02` | `0.147628045 m` | `1.886912837°` | `311.597007618` | `0.003209273438` | `0.955786302` | `2` | `1.048576000000e-05` | `7.723701509504e-02` |
| `5` | `3.194069318066e+02` | `0.141860863 m` | `1.855129091°` | `311.873903070` | `0.003206424103` | `1.000000000` | `1` | `3.355443200000e-06` | `4.495695341638e-02` |
| `6` | `3.194065401845e+02` | `0.141499753 m` | `1.850815682°` | `311.907622689` | `0.003206077464` | `1.000000000` | `1` | `1.073741824000e-06` | `3.379986120797e-03` |
| `7` | `3.194065396011e+02` | `0.141492580 m` | `1.850361778°` | `311.910665418` | `0.003206046188` | `1.000000000` | `1` | `3.435973836800e-07` | `1.749912606158e-04` |
| `8` | `3.194065395920e+02` | `0.141491398 m` | `1.850306951°` | `311.911022297` | `0.003206042520` | `1.000000000` | `1` | `1.099511627776e-07` | `2.247149424488e-05` |
| `9` | `3.194065395918e+02` | `0.141491220 m` | `1.850300181°` | `311.911066407` | `0.003206042067` | `1.000000000` | `1` | `3.518437208883e-08` | `2.974996074777e-06` |

En cada iteración se recalculan:

```text
residuos

Mahalanobis

pesos robustos

información efectiva

Hessiana

gradiente
```

#### Valores de los kernels

La siguiente tabla evalúa las funciones en varios residuos normalizados.

| $r$ | LS $\rho$ | Huber $\rho$ | Cauchy $\rho$ | Tukey $\rho$ | Geman-McClure $\rho$ | Huber $w$ | Cauchy $w$ | Tukey $w$ | GM $w$ |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.0` | `0.000000000` | `0.000000000` | `0.000000000` | `0.000000000` | `0.000000000` | `1.000000000` | `1.000000000` | `1.000000000` | `1.000000000` |
| `0.5` | `0.125000000` | `0.125000000` | `0.111571776` | `0.096354167` | `0.100000000` | `1.000000000` | `0.800000000` | `0.562500000` | `0.640000000` |
| `1.0` | `0.500000000` | `0.500000000` | `0.346573590` | `0.166666667` | `0.250000000` | `1.000000000` | `0.500000000` | `0.000000000` | `0.250000000` |
| `2.0` | `2.000000000` | `1.500000000` | `0.804718956` | `0.166666667` | `0.400000000` | `0.500000000` | `0.200000000` | `0.000000000` | `0.040000000` |
| `5.0` | `12.500000000` | `4.500000000` | `1.629048269` | `0.166666667` | `0.480769231` | `0.200000000` | `0.038461538` | `0.000000000` | `0.001479290` |
| `10.0` | `50.000000000` | `9.500000000` | `2.307560258` | `0.166666667` | `0.495049505` | `0.100000000` | `0.009900990` | `0.000000000` | `0.000098030` |

La pérdida cuadrática crece sin límite como $r^2$.

Huber pasa de crecimiento cuadrático a lineal.

Cauchy, Tukey y Geman-McClure reducen todavía más la influencia de residuos grandes.

#### Resumen validado

| Magnitud | Resultado |
|---|---:|
| Poses | `16` |
| Odometrías | `15` |
| Factores totales | `18` |
| Dimensión del estado | `48` |
| Estados didácticos | `108` |
| Iteraciones limpias | `5` |
| Iteraciones cuadráticas | `30` |
| Iteraciones robustas | `9` |
| RMSE inicial | `0.186802465 m` |
| RMSE limpio | `0.098189293 m` |
| RMSE cuadrático | `3.343673314 m` |
| RMSE robusto | `0.141491220 m` |
| RMSE angular inicial | `2.611627639°` |
| RMSE angular cuadrático | `47.639010772°` |
| RMSE angular robusto | `1.850300181°` |
| Mahalanobis falso inicial | `323.092077504` |
| Mahalanobis falso final | `311.911066407` |
| Peso falso inicial | `0.003095092915` |
| Peso falso final | `0.003206042067` |
| Peso cierre correcto | `1.000000000000` |
| Coste cuadrático inicial | `52259.064346393337` |
| Coste cuadrático final | `2760.084637277431` |
| Coste robusto inicial | `333.477952388201` |
| Coste robusto final | `319.406539591819` |
| Forma de $J$ | `(54, 48)` |
| Forma de $H$ | `(48, 48)` |
| Convergencia cuadrática | `sí` |
| Convergencia robusta | `sí` |

La conclusión del código es:

```text
sin el outlier:
la trayectoria se ajusta correctamente

con mínimos cuadrados:
la arista falsa conserva peso uno
y deforma todo el pose graph

con Huber:
la arista falsa recibe un peso muy pequeño
y la solución permanece cerca de la referencia

la robustez limita el daño,
pero no convierte el factor falso en correcto
```

---

### 6.7.46. Resultado visual

![Funciones robustas: mínimos cuadrados frente a Huber](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/07_funciones_robustas.png)

La imagen compara el mismo pose graph bajo dos objetivos diferentes.

#### Resultado sin función robusta

El panel no robusto muestra que el cierre falso conserva peso uno.

El optimizador intenta satisfacerlo desplazando y girando muchas poses.

La trayectoria resultante se aleja claramente de la geometría real y de la referencia sin outlier.

#### Resultado con Huber

El panel robusto muestra la misma inicialización y la misma arista falsa.

La diferencia es que Huber reduce su peso aproximadamente a:

```math
w_{\mathrm{falso}}
=
0.003206
```

El cierre correcto conserva peso uno y la solución permanece próxima a la trayectoria limpia.

#### Curvas de penalización, influencia y peso

Las gráficas comparan:

```text
mínimos cuadrados

Huber

Cauchy

Tukey

Geman-McClure
```

La pérdida cuadrática crece rápidamente.

Huber limita la influencia sin desconectar completamente el factor.

Los kernels redescendentes reducen todavía más el peso de errores grandes.

El mensaje visual principal es:

```text
mismo grafo

misma arista falsa

mínimos cuadrados:
el outlier domina

Huber:
el outlier pierde influencia
```

---

### 6.7.47. Vídeo o demostración visual

[07_funciones_robustas.webm](https://github.com/user-attachments/assets/dea489e7-bda0-4c8a-8111-b8d48c9a4424)

El vídeo graba toda la demostración desde la creación de la trayectoria hasta la comparación final.

Primero aparece la trayectoria real.

Después se incorporan progresivamente:

```text
las 16 poses

las 15 odometrías

el prior sobre x0

el cierre correcto
```

La odometría genera una estimación inicial con deriva.

A continuación se añade el cierre falso:

```text
x3 ───────── x11
```

La animación muestra su gran discrepancia inicial:

```text
Mahalanobis:
323.092078
```

#### Optimización cuadrática

La primera optimización fija:

```math
w_i=1
```

para todos los factores.

Durante cada iteración aparecen:

```text
coste cuadrático

RMSE de posición

RMSE angular

Mahalanobis del falso factor

peso del falso factor

damping

norma del incremento
```

La trayectoria se deforma progresivamente para reducir el falso cierre.

El resultado final alcanza:

```text
RMSE posición:
3.343673 m

RMSE angular:
47.639011°
```

#### Reinicio y optimización robusta

La animación vuelve exactamente a la misma estimación inicial.

Se introduce el kernel de Huber y comienza IRLS.

En cada iteración se recalculan:

```text
residuos

Mahalanobis

pesos

información efectiva

Hessiana

gradiente
```

El falso factor recibe un peso próximo a:

```text
0.0032
```

El cierre correcto conserva:

```text
1.0000
```

La trayectoria robusta converge a:

```text
RMSE posición:
0.141491 m

RMSE angular:
1.850300°
```

#### Curvas de los kernels

El vídeo dibuja progresivamente:

```text
pérdida ρ(r)

influencia ψ(r)

peso w(r)
```

para mínimos cuadrados, Huber, Cauchy, Tukey y Geman-McClure.

Esto permite observar que:

```text
mínimos cuadrados:
peso constante

Huber:
peso uno cerca del origen
y decrecimiento inverso después del umbral

Cauchy y Geman-McClure:
peso suave y redescendente

Tukey:
peso cero fuera de su intervalo
```

#### Comparación final

El vídeo termina mostrando simultáneamente:

```text
trayectoria real

estimación inicial

referencia sin outlier

solución cuadrática

solución robusta

cierre correcto

cierre falso

peso final de ambos cierres

curvas de pérdida, influencia y peso

historial de convergencia
```

El mensaje final es:

```text
mínimos cuadrados
confía plenamente en todos los factores

una arista falsa
puede deformar todo el grafo

Huber reduce su influencia

la verificación de asociaciones
sigue siendo la primera defensa
```

### 6.7.48. Resumen rápido

- Los mínimos cuadrados penalizan el error al cuadrado.
- Un residuo grande puede dominar el coste.
- Un outlier no es simplemente ruido gaussiano grande.
- Una asociación falsa crea una restricción inexistente.
- Una función robusta sustituye la pérdida cuadrática.
- Los M-estimadores minimizan una suma de pérdidas robustas.
- La función de influencia es la derivada de la pérdida.
- El peso es influencia dividida por residuo.
- En mínimos cuadrados todos los pesos son uno.
- El residuo debe normalizarse mediante su incertidumbre.
- Mahalanobis produce una discrepancia adimensional.
- Huber es cuadrática cerca de cero.
- Huber es lineal para residuos grandes.
- La influencia de Huber está limitada.
- Su peso decrece como \(\delta/|r|\).
- Huber es convexa.
- Cauchy reduce más los residuos grandes.
- Tukey puede asignar peso cero.
- Geman-McClure es redescendente.
- Las pérdidas redescendentes son no convexas.
- El parámetro de escala define el inicio de la robustez.
- Una escala grande se parece a mínimos cuadrados.
- Una escala pequeña reduce incluso inliers.
- IRLS actualiza pesos en cada iteración.
- El peso robusto multiplica la información.
- Hessiana y gradiente deben usar el mismo peso.
- El coste robusto debe utilizarse para aceptar pasos.
- Hard rejection utiliza pesos cero o uno.
- La robustez no reemplaza el gating.
- La robustez no reemplaza RANSAC.
- La robustez no corrige la identidad de una asociación.
- Los loop closures falsos son especialmente peligrosos.
- Un kernel limita su influencia.
- Switchable constraints añaden una variable de activación.
- DCS escala dinámicamente la covarianza.
- Max-mixtures representan hipótesis de ruido.
- Graduated non-convexity facilita pérdidas no convexas.
- Los objetos dinámicos pueden producir outliers.
- La calibración errónea puede producir residuos sistemáticos.
- Conviene mostrar pesos por factor.
- Conviene separar costes por tipo de arista.
- La referencia sin outlier permite evaluar el daño.
- La misma inicialización debe usarse en ambas comparaciones.
- La figura debe compartir los mismos límites de ejes.
- La curva de pérdida explica el comportamiento.
- La curva de influencia explica la fuerza ejercida.
- La curva de peso explica el escalado del factor.
- El RMSE robusto debería mejorar frente al cuadrático.
- Los inliers deben conservar peso próximo a uno.
- La defensa principal sigue siendo evitar factores falsos.

---

### 6.7.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Sitúa los outliers dentro del sistema completo |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Aplica kernels a restricciones pose-pose |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | Los cierres falsos motivan la robustez |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam) | Aplica kernels a factores pose-landmark |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#65-error-de-observaci%C3%B3n-pose-landmark) | Proporciona el residuo que será robustificado |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#66-asociaci%C3%B3n-de-datos) | Evita crear factores falsos |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Define factores y aristas |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-m%C3%ADnimos-cuadrados) | Introduce el objetivo cuadrático |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Normaliza los errores |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Resuelve el objetivo robusto |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Construye Hessiana y gradiente |
| Robust kernels | Nombre general de las funciones de pérdida robusta |
| Huber | Kernel convexo de influencia limitada |
| Cauchy | Kernel redescendente suave |
| Tukey | Kernel con peso cero fuera del umbral |
| Geman-McClure | Kernel redescendente no convexo |
| IRLS | Implementación iterativa mediante pesos |
| RANSAC | Rechazo geométrico previo a la optimización |
| Gating | Rechazo estadístico de candidatos |
| Switchable constraints | Variables que activan o desactivan factores |
| Dynamic Covariance Scaling | Escalado dinámico de información |
| Max-mixtures | Modelo de múltiples hipótesis de ruido |
| Graduated non-convexity | Continuación para pérdidas difíciles |
| ORB-SLAM3 | Utiliza verificación y robustez frente a outliers |
| OpenCV | Proporciona RANSAC y estimadores robustos |
| ICP robusto | Reduce correspondencias incorrectas |
| Scan matching | Necesita rechazo de correspondencias falsas |
| Bundle adjustment robusto | Aplica kernels al error de reproyección |
| SLAM semántico | Debe tratar detecciones incorrectas y objetos móviles |
| Sensores dinámicos | Generan residuos no compatibles con mapa estático |
| Estimación robusta | Marco estadístico general del apartado |

---

### 6.7.50. Siguiente lectura recomendada

Después de comprender las funciones robustas, la continuidad natural es:

```text
medición
→ residuo

residuo e incertidumbre
→ Mahalanobis

Mahalanobis
→ pérdida robusta

pérdida
→ influencia

influencia
→ peso

peso
→ sistema lineal robusto

sistema robusto
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **IRLS en detalle**  
   Para derivar la actualización de pesos y el sistema equivalente.

2. **Switchable constraints**  
   Para modelar explícitamente la activación de restricciones.

3. **Dynamic Covariance Scaling**  
   Para estudiar pose graph SLAM con loop closures falsos.

4. **Max-mixtures**  
   Para representar modelos de ruido multimodales.

5. **Graduated non-convexity**  
   Para optimizar kernels redescendentes con mayor estabilidad.

6. **RANSAC y asociación de datos**  
   Para evitar que los outliers lleguen al back-end.

7. **Bundle adjustment robusto**  
   Para aplicar kernels al error de reproyección.

8. **SLAM con objetos dinámicos**  
   Para separar cambios reales del entorno y errores de medición.

> **Idea de continuidad:**  
> Las funciones robustas modifican la forma en que el optimizador interpreta los residuos. Los errores pequeños conservan el comportamiento de mínimos cuadrados, mientras que los errores grandes pierden influencia. Esto protege la solución frente a mediciones atípicas, pero no sustituye la detección de asociaciones falsas. En un sistema de SLAM real, la verificación geométrica evita factores incorrectos y los kernels robustos actúan como una segunda línea de defensa.

---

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
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Extiende SLAM de un robot a varios agentes |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Cada robot construye un pose graph local |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | Un encuentro inter-robot actúa como cierre entre grafos |
| [6.4. Landmarks en SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam) | Los landmarks compartidos conectan mapas |
| [6.5. Error pose-landmark](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#65-error-de-observaci%C3%B3n-pose-landmark) | Permite crear factores compartidos mediante landmarks |
| [6.6. Asociación de datos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#66-asociaci%C3%B3n-de-datos) | Identifica lugares comunes entre robots |
| [6.7. Funciones robustas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#67-funciones-robustas) | Atenúa restricciones inter-robot falsas |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Define nodos y factores del grafo global |
| [5.2. Mediciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define residuos inter-robot |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-informaci%C3%B3n) | Pondera transformaciones compartidas |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Refina el grafo multi-robot |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Construye el sistema global por bloques |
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
| [5.5. Linealización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-linealizaci%C3%B3n) | Convierte factores no lineales en sistemas locales |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Gauss-Newton, LM y regiones de confianza |
| [5.7. Jacobianos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Analíticos, numéricos y automáticos |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Ejemplo principal para g2o y GTSAM |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | ORB-SLAM3, Cartographer y RTAB-Map |
| [6.4. Landmarks](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#64-landmarks-en-slam) | GTSAM, g2o, Ceres y bundle adjustment |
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

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

---

---

---

## ⬅️ Volver a las páginas anteriores

[Volver a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

También puedes regresar directamente a:

- [Índice de Grafos (5)](#indice-grafos-5)
- [Índice de Grafos (4)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#indice-grafos-4)
- [Índice de Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#indice-grafos-3)
- [Índice de Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#indice-grafos-2)
- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)