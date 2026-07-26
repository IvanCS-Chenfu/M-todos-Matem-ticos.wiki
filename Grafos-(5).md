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

$$
e_{ij}
=
\hat z_{ij}
-
z_{ij}
$$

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

$$
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
$$

La predicción se calcula a partir de la geometría entre la pose y el landmark:

$$
\hat r_{ij}
=
\sqrt{
(l_{x_j}-p_{x_i})^2
+
(l_{y_j}-p_{y_i})^2
}
$$

$$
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
$$

El residuo es:

$$
e_{ij}
=
\begin{bmatrix}
\hat r_{ij}-r_{ij}\\
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
\end{bmatrix}
$$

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

$$
\text{medición y predicción}
$$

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

$$
x_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

El landmark puntual es:

$$
l_j
=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}
\end{bmatrix}
$$

La observación depende de ambas variables:

$$
z_{ij}
=
h(x_i,l_j)
+
n_{ij}
$$

donde:

$$
n_{ij}
$$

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

$$
\hat z_{ij}
=
h(x_i,l_j)
$$

Si cambia la pose:

$$
x_i
$$

cambia la predicción.

Si el landmark es variable y cambia:

$$
l_j
$$

también cambia la predicción.

---

### 6.5.6. Residuo

En este apartado se utilizará la convención:

$$
e_{ij}
=
\hat z_{ij}
-
z_{ij}
$$

También es posible encontrar:

$$
e_{ij}
=
z_{ij}
-
\hat z_{ij}
$$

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

$$
d_{ij}
=
l_j-p_i
$$

con:

$$
p_i
=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

Por componentes:

$$
\Delta x_{ij}
=
l_{x_j}-p_{x_i}
$$

$$
\Delta y_{ij}
=
l_{y_j}-p_{y_i}
$$

---

### 6.5.8. Distancia predicha

La distancia geométrica es:

$$
\hat r_{ij}
=
\left\|
d_{ij}
\right\|_2
$$

Por tanto:

$$
\hat r_{ij}
=
\sqrt{
\Delta x_{ij}^2
+
\Delta y_{ij}^2
}
$$

La distancia no depende directamente de la orientación del robot.

---

### 6.5.9. Dirección global hacia el landmark

La dirección global es:

$$
\alpha_{ij}
=
\operatorname{atan2}
\left(
\Delta y_{ij},
\Delta x_{ij}
\right)
$$

Este ángulo se mide respecto al eje global.

Todavía no es el rumbo observado por el robot.

---

### 6.5.10. Rumbo predicho

El rumbo relativo se obtiene restando la orientación del robot:

$$
\hat\beta_{ij}
=
\operatorname{wrap}
\left(
\alpha_{ij}-\theta_i
\right)
$$

Por tanto:

$$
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
$$

---

### 6.5.11. Observación rango-rumbo

La predicción completa es:

$$
\hat z_{ij}
=
\begin{bmatrix}
\hat r_{ij}\\
\hat\beta_{ij}
\end{bmatrix}
$$

La medición es:

$$
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
$$

El residuo es:

$$
e_{ij}
=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
$$

con:

$$
e_r
=
\hat r_{ij}-r_{ij}
$$

$$
e_\beta
=
\operatorname{wrap}
\left(
\hat\beta_{ij}-\beta_{ij}
\right)
$$

---

### 6.5.12. Interpretación del error de distancia

Si:

$$
e_r>0
$$

la distancia predicha es mayor que la medida.

```text
predicción:
landmark más lejos

medición:
landmark más cerca
```

Si:

$$
e_r<0
$$

la predicción sitúa el landmark demasiado cerca.

---

### 6.5.13. Interpretación del error angular

Si:

$$
e_\beta>0
$$

la dirección predicha queda girada en sentido positivo respecto a la medición.

Si:

$$
e_\beta<0
$$

queda girada en sentido negativo.

La interpretación exacta depende de la convención de signos del sistema de coordenadas.

---

### 6.5.14. Normalización angular

La función:

$$
\operatorname{wrap}(\phi)
$$

transforma el ángulo al intervalo:

$$
[-\pi,\pi)
$$

Una forma habitual es:

$$
\operatorname{wrap}(\phi)
=
(\phi+\pi)
\bmod
2\pi
-
\pi
$$

Ejemplo:

$$
\hat\beta=179^\circ
$$

$$
\beta=-179^\circ
$$

La resta directa produce:

$$
358^\circ
$$

pero el error correcto es:

$$
-2^\circ
$$

---

### 6.5.15. Ejemplo geométrico sencillo

Supongamos:

$$
x_i
=
\begin{bmatrix}
1\\
2\\
30^\circ
\end{bmatrix}
$$

y:

$$
l_j
=
\begin{bmatrix}
5\\
5
\end{bmatrix}
$$

La diferencia global es:

$$
d_{ij}
=
\begin{bmatrix}
4\\
3
\end{bmatrix}
$$

La distancia predicha es:

$$
\hat r_{ij}
=
\sqrt{4^2+3^2}
=
5\ \text{m}
$$

La dirección global es:

$$
\alpha_{ij}
=
\operatorname{atan2}(3,4)
\approx
36.87^\circ
$$

El rumbo predicho es:

$$
\hat\beta_{ij}
=
36.87^\circ-30^\circ
=
6.87^\circ
$$

---

### 6.5.16. Ejemplo de residuo rango-rumbo

Supongamos que el sensor mide:

$$
z_{ij}
=
\begin{bmatrix}
4.80\ \text{m}\\
8.50^\circ
\end{bmatrix}
$$

La predicción anterior era:

$$
\hat z_{ij}
=
\begin{bmatrix}
5.00\ \text{m}\\
6.87^\circ
\end{bmatrix}
$$

Entonces:

$$
e_r
=
5.00-4.80
=
0.20\ \text{m}
$$

$$
e_\beta
=
6.87^\circ-8.50^\circ
=
-1.63^\circ
$$

El residuo es:

$$
e_{ij}
=
\begin{bmatrix}
0.20\ \text{m}\\
-1.63^\circ
\end{bmatrix}
$$

---

### 6.5.17. Unidades diferentes

El vector anterior mezcla:

```text
metros

radianes
```

No debe calcularse una norma euclídea directa sin ponderación.

No tendría sentido comparar:

$$
0.20\ \text{m}
$$

con:

$$
0.0284\ \text{rad}
$$

como si fueran la misma magnitud.

La covarianza resuelve este problema.

---

### 6.5.18. Covarianza de la observación

Para rango-rumbo:

$$
\Sigma_{ij}
=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
$$

donde:

- $\sigma_r$ es la desviación típica del rango;
- $\sigma_\beta$ es la desviación típica angular.

La covarianza expresa la incertidumbre del sensor.

---

### 6.5.19. Matriz de información

La matriz de información es:

$$
\Omega_{ij}
=
\Sigma_{ij}^{-1}
$$

Si la covarianza es diagonal:

$$
\Omega_{ij}
=
\begin{bmatrix}
1/\sigma_r^2&0\\
0&1/\sigma_\beta^2
\end{bmatrix}
$$

Una componente precisa recibe mayor peso.

Una componente incierta recibe menor peso.

---

### 6.5.20. Error de Mahalanobis

El error ponderado es:

$$
s_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Con covarianza diagonal:

$$
s_{ij}
=
\frac{e_r^2}{\sigma_r^2}
+
\frac{e_\beta^2}{\sigma_\beta^2}
$$

Esta expresión compara cada componente con su propia escala de incertidumbre.

---

### 6.5.21. Coste de la observación

La contribución cuadrática puede definirse como:

$$
F_{ij}
=
\frac{1}{2}
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

El coste total incluye todas las observaciones:

$$
F_{\mathrm{landmarks}}
=
\sum_{(i,j)\in E_{\mathrm{obs}}}
F_{ij}
$$

---

### 6.5.22. Observación cartesiana local

Un sensor también puede proporcionar:

$$
z_{ij}^{\mathrm{cart}}
=
\begin{bmatrix}
z_x\\
z_y
\end{bmatrix}
$$

La predicción es:

$$
\hat z_{ij}^{\mathrm{cart}}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
$$

El residuo es:

$$
e_{ij}^{\mathrm{cart}}
=
\hat z_{ij}^{\mathrm{cart}}
-
z_{ij}^{\mathrm{cart}}
$$

---

### 6.5.23. Rotación del marco global al local

La matriz global del robot es:

$$
R(\theta_i)
=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
$$

Para transformar un vector global al marco del robot se utiliza:

$$
R(\theta_i)^T
$$

Por tanto:

$$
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
$$

---

### 6.5.24. Conversión entre cartesiano y rango-rumbo

Desde coordenadas locales:

$$
z_x
$$

y:

$$
z_y
$$

se obtiene:

$$
r
=
\sqrt{z_x^2+z_y^2}
$$

$$
\beta
=
\operatorname{atan2}(z_y,z_x)
$$

En sentido inverso:

$$
z_x
=
r\cos\beta
$$

$$
z_y
=
r\sin\beta
$$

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

$$
T_{RS}
$$

donde:

- $R$ representa el marco del robot;
- $S$ representa el marco del sensor.

La predicción correcta debe incluir esa transformación.

---

### 6.5.27. Extrínseca del sensor

Si la pose global del robot es:

$$
T_{WR}
$$

y la transformación robot-sensor es:

$$
T_{RS}
$$

la pose global del sensor es:

$$
T_{WS}
=
T_{WR}T_{RS}
$$

El landmark debe transformarse al marco del sensor mediante:

$$
p_S
=
T_{SW}p_W
$$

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

$$
Y
=
\begin{bmatrix}
X\\
L\\
C
\end{bmatrix}
$$

donde:

$$
C
$$

contiene parámetros intrínsecos o extrínsecos.

La observación pasa a ser:

$$
\hat z_{ij}
=
h(x_i,l_j,C)
$$

---

### 6.5.30. Jacobiano de la observación

La linealización es:

$$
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
$$

donde:

$$
A_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta x_i}
$$

$$
B_{ij}
=
\frac{\partial e_{ij}}
{\partial\Delta l_j}
$$

---

### 6.5.31. Jacobiano del rango

Sea:

$$
q
=
\Delta x^2+\Delta y^2
$$

y:

$$
\hat r
=
\sqrt q
$$

Las derivadas respecto al landmark son:

$$
\frac{\partial\hat r}
{\partial l_x}
=
\frac{\Delta x}{\hat r}
$$

$$
\frac{\partial\hat r}
{\partial l_y}
=
\frac{\Delta y}{\hat r}
$$

Respecto a la posición de la pose cambian de signo.

---

### 6.5.32. Jacobiano del rumbo

La dirección global es:

$$
\alpha
=
\operatorname{atan2}(\Delta y,\Delta x)
$$

Sus derivadas son:

$$
\frac{\partial\alpha}
{\partial\Delta x}
=
-\frac{\Delta y}{q}
$$

$$
\frac{\partial\alpha}
{\partial\Delta y}
=
\frac{\Delta x}{q}
$$

Como:

$$
\hat\beta
=
\alpha-\theta
$$

se cumple:

$$
\frac{\partial\hat\beta}
{\partial\theta}
=
-1
$$

---

### 6.5.33. Jacobiano completo rango-rumbo

Con el orden:

$$
x_i=
\begin{bmatrix}
p_x&p_y&\theta
\end{bmatrix}^T
$$

el jacobiano de la predicción respecto a la pose es:

$$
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
$$

Respecto al landmark:

$$
\frac{\partial h}{\partial l_j}
=
\begin{bmatrix}
\Delta x/\hat r&
\Delta y/\hat r
\\
-\Delta y/q&
\Delta x/q
\end{bmatrix}
$$

El signo final depende de la convención utilizada para el residuo.

---

### 6.5.34. Sensibilidad cerca del robot

Cuando:

$$
\hat r\rightarrow0
$$

aparecen divisiones por:

$$
\hat r
$$

y:

$$
q
$$

El rumbo deja de estar bien definido si el landmark coincide con la pose.

Por ello suele imponerse un alcance mínimo.

---

### 6.5.35. Sensibilidad angular a larga distancia

Un pequeño error angular puede desplazar mucho la predicción cartesiana de un landmark lejano.

Aproximadamente:

$$
\Delta s
\approx
r\Delta\theta
$$

Con:

$$
r=10\ \text{m}
$$

y:

$$
\Delta\theta=1^\circ
\approx0.01745\ \text{rad}
$$

el desplazamiento lateral aproximado es:

$$
0.1745\ \text{m}
$$

---

### 6.5.36. Landmark conocido

Si el landmark es conocido:

$$
l_j
=
l_j^{\mathrm{fijo}}
$$

el factor solo optimiza la pose.

El jacobiano global contiene un bloque asociado a:

$$
x_i
$$

pero no columnas para:

$$
l_j
$$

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

$$
z_{ij}
\rightarrow
l_k
$$

con:

$$
k\neq j
$$

el residuo puede ser muy grande.

Una asociación falsa puede mover:

- una pose;
- un landmark;
- varias poses conectadas;
- gran parte del mapa.

---

### 6.5.40. Funciones robustas

Una pérdida robusta sustituye el coste cuadrático:

$$
\frac{1}{2}s
$$

por:

$$
\rho(s)
$$

donde:

$$
s
=
e^T\Omega e
$$

El objetivo es reducir la influencia de residuos extremos sin ignorar las observaciones coherentes.

---

### 6.5.41. Kernel de Huber

Para un umbral:

$$
\delta
$$

el coste de Huber puede escribirse como:

$$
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
$$

Los residuos pequeños conservan comportamiento cuadrático.

Los grandes crecen de forma aproximadamente lineal.

---

### 6.5.42. Error de reproyección visual

En una cámara, el landmark 3D se proyecta a píxel:

$$
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
$$

La medición es:

$$
z_{ij}
=
\begin{bmatrix}
u_{ij}\\
v_{ij}
\end{bmatrix}
$$

El residuo es:

$$
e_{ij}^{\mathrm{repr}}
=
\hat z_{ij}
-
z_{ij}
$$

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

$$
F
=
\sum_{i,j}
e_{ij}^{T}
\Omega_{ij}
e_{ij}
$$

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

$$
x_0=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

El landmark es:

$$
l_0=
\begin{bmatrix}
l_x\\
l_y
\end{bmatrix}
$$

La observación es:

$$
z=
\begin{bmatrix}
r\\
\beta
\end{bmatrix}
$$

La predicción se calcula mediante:

$$
\hat z=h(x_0,l_0)
$$

y el residuo utiliza:

$$
e=\hat z-z
$$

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

$$
T_{WS}=T_{WR}T_{RS}
$$

El landmark se expresa en el marco del sensor:

$$
p_S=R_S^T(l-p_S^W)
$$

Si:

$$
p_S=
\begin{bmatrix}
x_S\\
y_S
\end{bmatrix}
$$

la predicción es:

$$
\hat r=\sqrt{x_S^2+y_S^2}
$$

$$
\hat\beta=\operatorname{atan2}(y_S,x_S)
$$

El residuo angular se normaliza al intervalo:

$$
[-\pi,\pi)
$$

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

$$
\Sigma=
\begin{bmatrix}
\sigma_r^2&0\\
0&\sigma_\beta^2
\end{bmatrix}
$$

$$
\Omega=\Sigma^{-1}
$$

$$
s=e^T\Omega e
$$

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

$$
J=
\begin{bmatrix}
J_x&J_l
\end{bmatrix}
\in\mathbb{R}^{2\times5}
$$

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


$$
\Sigma=
\begin{bmatrix}
0.014400000000&0\\
0&0.001474348312
\end{bmatrix}
$$

$$
\Omega=
\begin{bmatrix}
69.444444444&0\\
0&678.265774796
\end{bmatrix}
$$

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


$$
J_x=
\begin{bmatrix}
-0.712813063&-0.701354074&-0.002203964\\
0.149934947&-0.152384641&-1.061215248
\end{bmatrix}
$$

$$
J_l=
\begin{bmatrix}
0.712813063&0.701354074\\
-0.149934947&0.152384641
\end{bmatrix}
$$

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

$$
e=
\begin{bmatrix}
e_r\\
e_\beta
\end{bmatrix}
$$

La covarianza explica cómo se combinan metros y radianes.

La animación calcula:

$$
s=e^T\Omega e
$$

y:

$$
F=\frac{1}{2}s
$$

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

$$
z_k
$$

y los landmarks almacenados son:

$$
L=
\left\{
l_0,l_1,\ldots,l_M
\right\}
$$

la asociación busca una correspondencia:

$$
c_k
\in
\left\{
0,1,\ldots,M,\varnothing
\right\}
$$

donde:

$$
c_k=j
$$

significa que la observación procede del landmark:

$$
l_j
$$

y:

$$
c_k=\varnothing
$$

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

$$
z_k
\longleftrightarrow
l_j
$$

Puede representarse mediante:

$$
c_k=j
$$

También puede asociar dos observaciones de instantes distintos:

$$
z_k^{(t)}
\longleftrightarrow
z_m^{(t-1)}
$$

o dos lugares:

$$
\mathcal{I}_t
\longleftrightarrow
\mathcal{I}_r
$$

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

$$
z_k
\rightarrow
l_j
$$

y ambos representan el mismo elemento físico.

#### Asociación dudosa

Existen varios candidatos plausibles y la evidencia no permite decidir con seguridad.

#### Asociación falsa

La observación se conecta a un landmark diferente del que la produjo.

#### Observación nueva o no asociada

$$
z_k
\rightarrow
\varnothing
$$

Puede crear un nuevo landmark, permanecer pendiente o descartarse.

---

### 6.6.7. Hipótesis de asociación

Para una observación:

$$
z_k
$$

puede construirse un conjunto de hipótesis:

$$
\mathcal{H}_k
=
\left\{
h_{k0},
h_{k1},
\ldots,
h_{kM},
h_{k\varnothing}
\right\}
$$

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

$$
\operatorname{id}(z_k)
=
\operatorname{id}(l_j)
$$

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

$$
d_k
$$

El landmark almacenado puede tener:

$$
d_j
$$

Se calcula una distancia:

$$
D_{kj}
=
D(d_k,d_j)
$$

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

$$
x_i
$$

y un landmark:

$$
l_j
$$

la observación predicha es:

$$
\hat z_{ij}
=
h(x_i,l_j)
$$

La medición actual es:

$$
z_k
$$

La innovación o residuo candidato puede escribirse como:

$$
\nu_{kj}
=
z_k-\hat z_{ij}
$$

La convención de signo puede invertirse si se utiliza coherentemente.

---

### 6.6.14. Compatibilidad geométrica

Una asociación es geométricamente plausible si la medición es compatible con la predicción.

En rango-rumbo:

$$
\nu_{kj}
=
\begin{bmatrix}
r_k-\hat r_{ij}\\
\operatorname{wrap}
\left(
\beta_k-\hat\beta_{ij}
\right)
\end{bmatrix}
$$

Una diferencia pequeña en distancia y ángulo favorece la asociación.

---

### 6.6.15. Incertidumbre de innovación

La innovación no debe evaluarse sin considerar incertidumbre.

Una aproximación lineal es:

$$
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R_k
$$

donde:

- $\Sigma_x$ es la incertidumbre de la pose;
- $\Sigma_l$ es la incertidumbre del landmark;
- $R_k$ es la covarianza de la medición;
- $H_x$ y $H_l$ son jacobianos.

Una predicción incierta admite una región de compatibilidad mayor.

---

### 6.6.16. Distancia de Mahalanobis

La compatibilidad normalizada se calcula mediante:

$$
d_{kj}^2
=
\nu_{kj}^T
S_{kj}^{-1}
\nu_{kj}
$$

Esta distancia:

- combina componentes con unidades distintas;
- tiene en cuenta correlaciones;
- adapta el criterio a la incertidumbre;
- permite utilizar umbrales estadísticos.

---

### 6.6.17. Gating

El *gating* elimina candidatos claramente incompatibles.

Una asociación pasa el gate si:

$$
d_{kj}^2
\le
\gamma
$$

El umbral:

$$
\gamma
$$

depende de:

- la dimensión de la medición;
- el nivel de confianza;
- el modelo estadístico;
- el coste de aceptar falsos candidatos.

Los candidatos fuera del gate no continúan a fases más costosas.

---

### 6.6.18. Región de gating

Para una observación 2D con incertidumbre gaussiana, el gate puede representarse como una elipse.

$$
\nu^T
S^{-1}
\nu
=
\gamma
$$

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

$$
j^*
=
\arg\min_j
\left\|
z_k-\hat z_{ij}
\right\|_2
$$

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

$$
j^*
=
\arg\min_j
d_{kj}^2
$$

sujeto a:

$$
d_{kj^*}^2
\le
\gamma
$$

La asociación se acepta únicamente si el mejor candidato también es compatible.

---

### 6.6.21. Coste combinado

Puede combinarse información descriptiva y geométrica:

$$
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
$$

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

$$
C=
\begin{bmatrix}
C_{00}&C_{01}&\cdots&C_{0M}\\
C_{10}&C_{11}&\cdots&C_{1M}\\
\vdots&\vdots&\ddots&\vdots\\
C_{K0}&C_{K1}&\cdots&C_{KM}
\end{bmatrix}
$$

Cada fila representa una observación.

Cada columna representa un landmark.

Los candidatos fuera del gate pueden asignarse a:

$$
+\infty
$$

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

$$
a_{kj}\in\{0,1\}
$$

se imponen:

$$
\sum_j a_{kj}\le1
$$

$$
\sum_k a_{kj}\le1
$$

Estas restricciones evitan duplicidades locales.

---

### 6.6.25. Problema de asignación

El matching global puede formularse como:

$$
\min_A
\sum_k\sum_j
a_{kj}C_{kj}
$$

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

$$
D_1
$$

y:

$$
D_2
$$

con:

$$
D_1\le D_2
$$

Puede exigirse:

$$
\frac{D_1}{D_2}
<
\tau
$$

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

$$
j
=
\arg\min_m C_{km}
$$

y:

$$
k
=
\arg\min_n C_{nj}
$$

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

$$
e_k
\le
\tau_{\mathrm{geom}}
$$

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

$$
p_2^T F p_1
=
0
$$

o, con cámaras calibradas:

$$
\tilde p_2^T E\tilde p_1
=
0
$$

La distancia a la línea epipolar permite rechazar matches visuales incompatibles.

La geometría epipolar verifica correspondencias 2D-2D.

---

### 6.6.35. PnP y error de reproyección

Si se conocen landmarks 3D y observaciones 2D, una hipótesis de pose puede estimarse mediante PnP.

La asociación se verifica proyectando:

$$
\hat z_{ij}
=
\pi
\left(
T_{CW_i}l_j
\right)
$$

y calculando:

$$
e_{ij}^{\mathrm{repr}}
=
z_{ij}-\hat z_{ij}
$$

RANSAC-PnP permite separar inliers y outliers.

---

### 6.6.36. Correspondencias en ICP

ICP alterna dos pasos.

#### Asociación

Para cada punto transformado se busca un punto compatible en la nube de referencia.

#### Estimación

Se calcula la transformación que minimiza el error.

En el caso punto a punto:

$$
F(T)
=
\sum_k
\left\|
q_{c(k)}-Tp_k
\right\|_2^2
$$

La asociación:

$$
c(k)
$$

se actualiza iterativamente.

---

### 6.6.37. ICP punto a plano

En punto a plano se minimiza:

$$
F(T)
=
\sum_k
\left[
n_{c(k)}^T
\left(
Tp_k-q_{c(k)}
\right)
\right]^2
$$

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

$$
\mathcal{O}_t
$$

con un lugar anterior:

$$
\mathcal{L}_r
$$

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

$$
x_i
\longleftrightarrow
l_j^{\mathrm{incorrecto}}
$$

o:

$$
x_i
\longleftrightarrow
x_r^{\mathrm{incorrecto}}
$$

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

$$
P(c_k=j\mid z_k)
$$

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

`<33_asociacion_datos.py>: se hará más adelante cuando se cree el código del apartado.`

El futuro script deberá simular:

```text
una pose del robot

landmarks conocidos

observaciones actuales con ruido

descriptores

predicciones geométricas

candidatos

gating

matriz de costes

matching

verificación

asociaciones correctas

asociaciones dudosas

asociaciones falsas

observaciones nuevas
```

Una configuración didáctica adecuada será:

```text
landmarks reales:
l0, l1, l2, l3, l4, l5

observaciones:
z0, z1, z2, z3, z4, z5, z6

casos:
4 asociaciones correctas
1 asociación dudosa
1 candidato falso
1 observación nueva
```

El escenario deberá ser determinista.

Las mismas observaciones y decisiones deben reproducirse en cada ejecución.

Las funciones previstas podrán ser:

```python
def normalizar_angulo():
    ...

def validar_pose():
    ...

def validar_landmark():
    ...

def validar_observacion():
    ...

def validar_descriptor():
    ...

def crear_covarianza_diagonal():
    ...

def calcular_matriz_informacion():
    ...

def crear_pose_robot():
    ...

def crear_landmarks_reales():
    ...

def crear_descriptores_landmarks():
    ...

def crear_observaciones_reales():
    ...

def añadir_ruido_observaciones():
    ...

def crear_descriptor_observacion():
    ...

def crear_alias_perceptual():
    ...

def predecir_observacion():
    ...

def calcular_innovacion():
    ...

def calcular_jacobiano_pose():
    ...

def calcular_jacobiano_landmark():
    ...

def calcular_covarianza_innovacion():
    ...

def calcular_distancia_euclidea():
    ...

def calcular_distancia_mahalanobis():
    ...

def calcular_distancia_descriptor():
    ...

def calcular_coste_semantico():
    ...

def calcular_coste_temporal():
    ...

def normalizar_costes():
    ...

def calcular_coste_combinado():
    ...

def aplicar_gate_geometrico():
    ...

def aplicar_gate_descriptor():
    ...

def generar_candidatos():
    ...

def ordenar_candidatos():
    ...

def seleccionar_vecino_mas_cercano():
    ...

def comprobar_ratio_candidatos():
    ...

def comprobar_match_mutuo():
    ...

def crear_matriz_costes():
    ...

def añadir_asignaciones_nulas():
    ...

def resolver_asignacion_hungara():
    ...

def validar_restriccion_uno_a_uno():
    ...

def estimar_transformacion_rigida_2d():
    ...

def calcular_errores_geometricos():
    ...

def verificar_correspondencias_ransac():
    ...

def clasificar_inliers_outliers():
    ...

def comprobar_consistencia_conjunta():
    ...

def clasificar_asociacion():
    ...

def crear_landmark_nuevo():
    ...

def actualizar_historial_landmark():
    ...

def crear_grafo_asociaciones():
    ...

def crear_factor_desde_asociacion():
    ...

def calcular_metricas_asociacion():
    ...

def calcular_matriz_confusion():
    ...

def calcular_precision():
    ...

def calcular_recall():
    ...

def calcular_f1():
    ...

def crear_resultado_asociacion_datos():
    ...

def crear_estado_animacion():
    ...

def crear_estados_animacion():
    ...

def validar_gating():
    ...

def validar_matriz_costes():
    ...

def validar_matching():
    ...

def validar_ransac():
    ...

def validar_clasificacion():
    ...

def validar_metricas():
    ...

def validar_resultados():
    ...
```

#### Modelo de observación

El programa podrá utilizar rango-rumbo:

$$
z_k=
\begin{bmatrix}
r_k\\
\beta_k
\end{bmatrix}
$$

Para cada landmark candidato:

$$
\hat z_j
=
h(x,l_j)
$$

La innovación será:

$$
\nu_{kj}
=
z_k-\hat z_j
$$

El error angular deberá normalizarse.

#### Covarianza de innovación

El código deberá calcular:

$$
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_{l_j}H_l^T
+
R_k
$$

Después:

$$
d_{kj}^2
=
\nu_{kj}^T
S_{kj}^{-1}
\nu_{kj}
$$

#### Gating

Una asociación seguirá siendo candidata si:

$$
d_{kj}^2
\le
\gamma
$$

El resultado deberá guardar:

```text
dentro del gate

fuera del gate

motivo del rechazo

distancia de Mahalanobis

umbral
```

#### Descriptores

Cada landmark y observación deberá tener un descriptor determinista.

El ejemplo incluirá:

```text
descriptores claramente diferentes

dos descriptores parecidos

un alias perceptual
```

Se calcularán:

```text
mejor distancia

segunda mejor distancia

ratio

match mutuo
```

#### Matriz de costes

El script deberá construir una tabla similar a:

| Observación | \(l_0\) | \(l_1\) | \(l_2\) | \(l_3\) | Nuevo |
|---|---:|---:|---:|---:|---:|
| \(z_0\) | coste | \(\infty\) | coste | \(\infty\) | coste nulo |
| \(z_1\) | \(\infty\) | coste | coste | \(\infty\) | coste nulo |
| \(z_2\) | coste | coste | \(\infty\) | coste | coste nulo |

Los valores reales se calcularán al crear el código.

#### Asignación global

El programa comparará:

```text
vecino más cercano independiente

matching global uno-a-uno
```

Se mostrará un caso donde el matching independiente asigna dos observaciones al mismo landmark.

La asignación global deberá corregir esa duplicidad.

#### Asociación dudosa

Una observación será dudosa cuando:

- dos candidatos tengan costes próximos;
- el ratio sea insuficiente;
- la geometría no sea concluyente;
- la decisión global dependa de otras observaciones.

El programa deberá conservar:

```text
mejor candidato

segundo candidato

diferencia de coste

nivel de confianza
```

#### Asociación falsa

El ejemplo deberá contener una asociación visualmente atractiva pero geométricamente incorrecta.

La secuencia será:

```text
descriptor parecido

candidato generado

gate o RANSAC

rechazo geométrico
```

También podrá mostrarse qué ocurriría si se aceptara incorrectamente.

#### RANSAC

El código deberá crear correspondencias sintéticas y estimar una transformación rígida 2D.

Se calcularán:

```text
hipótesis probadas

inliers

outliers

fracción de inliers

RMSE geométrico

transformación estimada
```

#### Grafo de asociaciones

El resultado podrá representarse como grafo bipartito:

```text
observaciones
↔
landmarks
```

Las aristas deberán guardar:

```text
coste descriptivo

coste geométrico

Mahalanobis

ratio

estado

motivo

confianza
```

#### Métricas mínimas

El programa deberá calcular:

```text
número de landmarks

número de observaciones

candidatos totales

candidatos tras gating

asociaciones aceptadas

asociaciones dudosas

asociaciones rechazadas

observaciones nuevas

verdaderos positivos

falsos positivos

falsos negativos

verdaderos negativos

precision

recall

F1

exactitud de asignación

inliers de RANSAC

outliers de RANSAC

RMSE geométrico

coste total del matching

duplicidades del vecino más cercano

duplicidades del matching global
```

#### Comparaciones didácticas

El script deberá comparar:

```text
solo descriptor

solo geometría euclídea

Mahalanobis

descriptor + Mahalanobis

matching independiente

matching global

sin RANSAC

con RANSAC
```

Esto permitirá observar que ninguna comprobación aislada resuelve todos los casos.

#### Validaciones

Se deberá comprobar:

- poses de dimensión tres;
- landmarks de dimensión dos;
- observaciones con dimensión correcta;
- valores finitos;
- ángulos normalizados;
- covarianzas simétricas;
- covarianzas definidas positivas;
- información igual a la inversa;
- descriptores con dimensión constante;
- distancias no negativas;
- matriz de costes con forma correcta;
- gates coherentes;
- candidatos fuera del gate rechazados;
- restricciones uno-a-uno;
- asignaciones nulas disponibles;
- ninguna observación asignada dos veces;
- ningún landmark asignado dos veces cuando aplique;
- matching global con coste válido;
- ratio calculado con candidatos ordenados;
- match mutuo coherente;
- RANSAC con muestra mínima válida;
- inliers y outliers disjuntos;
- suma de inliers y outliers correcta;
- transformación estimada finita;
- asociación falsa rechazada;
- asociaciones correctas aceptadas;
- asociación dudosa conservada como ambigua;
- observación nueva no forzada a un landmark;
- matriz de confusión coherente;
- métricas dentro de sus intervalos;
- resultados reproducibles;
- imagen con los cinco tipos visuales;
- estados suficientes para la animación.

Hasta que se cree el código, este subapartado permanecerá como marcador.

---

### 6.6.46. Resultado visual

`<33_asociacion_datos.png>: se hará más adelante cuando se cree el código del apartado.`

La futura figura deberá mostrar:

- pose del robot;
- landmarks reales;
- observaciones actuales;
- candidatos;
- gates geométricos;
- asociaciones correctas;
- asociaciones dudosas;
- asociaciones falsas;
- asociaciones rechazadas;
- observaciones nuevas;
- leyenda clara.

Una composición adecuada tendrá cuatro paneles.

#### Panel izquierdo: escena real

Mostrará:

```text
pose del robot

landmarks del mapa

campo de visión

observaciones generadas
```

#### Panel central izquierdo: candidatos

Mostrará:

```text
todas las conexiones candidatas

distancias descriptivas

gates geométricos

candidatos descartados
```

Las líneas podrán ser semitransparentes para evitar saturación.

#### Panel central derecho: matching

Mostrará:

```text
asociaciones correctas

asociación dudosa

asociación visual falsa

observación nueva
```

#### Panel derecho: verificación final

Mostrará:

```text
asociaciones aceptadas

asociaciones rechazadas

inliers de RANSAC

outliers

costes finales

precision y recall
```

Una leyenda posible será:

| Elemento | Significado |
|---|---|
| Círculo negro | Landmark real |
| Triángulo azul | Observación |
| Línea verde | Asociación correcta aceptada |
| Línea amarilla discontinua | Asociación dudosa |
| Línea roja | Asociación falsa propuesta |
| Línea roja tachada | Asociación falsa rechazada |
| Línea gris | Candidato descartado |
| Elipse | Gate de Mahalanobis |
| Estrella morada | Observación nueva |
| Punto verde | Inlier de RANSAC |
| Cruz roja | Outlier de RANSAC |

La figura deberá permitir reconocer inmediatamente:

```text
verdadero match

match ambiguo

falso match

observación sin correspondencia
```

El mensaje visual será:

```text
el descriptor genera candidatos

el gate elimina incompatibles

el matching resuelve conflictos

la geometría verifica

solo las asociaciones aceptadas
se convierten en factores
```

---

### 6.6.47. Vídeo o demostración visual

`<Vídeo de 33_asociacion_datos.py>: se hará más adelante cuando se cree el código y la animación del apartado.`

En este apartado el vídeo es recomendable.

La asociación de datos contiene varias decisiones consecutivas que se entienden mejor de forma temporal.

La secuencia propuesta será:

1. mostrar la pose del robot;
2. colocar los landmarks reales;
3. mostrar el campo de visión;
4. generar las observaciones;
5. añadir ruido;
6. crear descriptores;
7. comparar cada observación con todos los landmarks;
8. dibujar conexiones candidatas;
9. calcular distancias descriptivas;
10. ordenar candidatos;
11. mostrar el primer y segundo vecino;
12. calcular el ratio;
13. aplicar match mutuo;
14. predecir observaciones;
15. dibujar gates de Mahalanobis;
16. rechazar candidatos fuera del gate;
17. construir la matriz de costes;
18. ejecutar vecino más cercano;
19. mostrar una duplicidad;
20. ejecutar matching global;
21. resolver el conflicto uno-a-uno;
22. destacar asociaciones correctas;
23. mostrar la asociación dudosa;
24. presentar el alias perceptual;
25. enseñar por qué parece correcto;
26. ejecutar verificación geométrica;
27. mostrar RANSAC;
28. contar inliers;
29. marcar outliers;
30. rechazar la asociación falsa;
31. identificar la observación nueva;
32. crear un nuevo landmark o dejarla pendiente;
33. construir factores solo con asociaciones aceptadas;
34. mostrar el peligro de aceptar el falso match;
35. comparar el grafo correcto y el deformado;
36. calcular precision, recall y F1;
37. relacionar el proceso con loop closure;
38. relacionarlo con OpenCV;
39. relacionarlo con ORB-SLAM3;
40. relacionarlo con ICP y scan matching.

```text
INSERTAR VÍDEO DE LA ANIMACIÓN COMPLETA DE ASOCIACIÓN DE DATOS AQUÍ
```

Durante la fase de candidatos podrán aparecer:

```text
observación actual

landmark candidato

distancia descriptiva

distancia geométrica

Mahalanobis

dentro o fuera del gate
```

Durante el matching podrán aparecer:

```text
matriz de costes

mejor candidato

segundo candidato

ratio

match mutuo

asignación nula

coste global
```

Durante RANSAC podrán aparecer:

```text
hipótesis actual

transformación estimada

inliers

outliers

fracción de inliers

RMSE
```

La animación deberá mostrar con claridad una asociación falsa.

Primero parecerá válida por apariencia.

Después fallará la comprobación geométrica.

También podrá mostrarse una simulación alternativa:

```text
si se acepta:
se añade un factor falso

consecuencia:
el grafo intenta deformarse
```

El mensaje final será:

```text
detectar no es asociar

el parecido propone

la incertidumbre filtra

el matching resuelve conflictos

la geometría verifica

una asociación falsa
puede dañar todo el SLAM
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

> **Estado:** apartado preparado para su desarrollo.

Introducirá mecanismos para reducir el efecto de medidas erróneas y asociaciones incorrectas.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

> **Estado:** apartado preparado para su desarrollo.

Tratará la relación y fusión de trayectorias, mapas y restricciones procedentes de varios robots.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

> **Estado:** apartado preparado para su desarrollo.

Recursos prácticos para implementar, visualizar y experimentar con algoritmos y optimización de grafos.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

> **Estado:** apartado preparado para su desarrollo.

Recopilará librerías de Python, ROS2 y herramientas especializadas para grafos y Graph SLAM.

[⬆️ Volver al índice de Grafos (5)](#indice-grafos-5)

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