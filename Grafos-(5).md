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

$$
\hat z_j=h(x,l_j)
$$

$$
\nu_{kj}=z_k-\hat z_j
$$

La covarianza de innovación es:

$$
S_{kj}
=
H_x\Sigma_xH_x^T
+
H_l\Sigma_lH_l^T
+
R
$$

La distancia de Mahalanobis es:

$$
d_{kj}^2
=
\nu_{kj}^TS_{kj}^{-1}\nu_{kj}
$$

El candidato supera el gate cuando:

$$
d_{kj}^2\le 9.21
$$

El coste combinado utiliza apariencia y geometría:

$$
C_{kj}
=
0.48\,C_{kj}^{\mathrm{descriptor}}
+
0.52\,C_{kj}^{\mathrm{geometría}}
$$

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

$$
F_i
=
\frac{1}{2}
e_i^T
\Omega_i
e_i
$$

Si definimos:

$$
s_i
=
e_i^T
\Omega_i
e_i
$$

entonces:

$$
F_i
=
\frac{1}{2}s_i
$$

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

$$
F_i
=
\rho(s_i)
$$

donde:

$$
\rho
$$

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

$$
F(Y)
=
\frac{1}{2}
\sum_i
e_i(Y)^T
\Omega_i
e_i(Y)
$$

donde:

- $Y$ es el estado;
- $e_i$ es el residuo del factor;
- $\Omega_i$ es su matriz de información.

Si:

$$
r_i
=
\sqrt{
e_i^T\Omega_i e_i
}
$$

el coste escalar del factor es:

$$
F_i
=
\frac{1}{2}r_i^2
$$

---

### 6.7.4. Crecimiento cuadrático

La penalización cuadrática es:

$$
\rho_{\mathrm{LS}}(r)
=
\frac{1}{2}r^2
$$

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

$$
x_0
$$

y:

$$
x_4
$$

están próximos cuando en realidad no lo están.

El optimizador cuadrático puede doblar la trayectoria para satisfacer esa arista.

---

### 6.7.7. Qué es una función robusta

Una función robusta sustituye:

$$
\frac{1}{2}r^2
$$

por:

$$
\rho(r)
$$

o, según la implementación:

$$
\rho(s)
$$

con:

$$
s=r^2
$$

Es importante comprobar qué argumento espera cada biblioteca.

---

### 6.7.8. M-estimadores

Un M-estimador busca:

$$
Y^*
=
\arg\min_Y
\sum_i
\rho(r_i(Y))
$$

La función:

$$
\rho
$$

determina cuánto contribuye cada residuo.

Los mínimos cuadrados son un caso particular:

$$
\rho(r)
=
\frac{1}{2}r^2
$$

---

### 6.7.9. Función de influencia

La función de influencia es:

$$
\psi(r)
=
\frac{d\rho(r)}{dr}
$$

Indica cómo cambia el coste cuando aumenta el residuo.

Para mínimos cuadrados:

$$
\psi_{\mathrm{LS}}(r)
=
r
$$

La influencia crece sin límite.

---

### 6.7.10. Función de peso

El peso robusto puede definirse como:

$$
w(r)
=
\frac{\psi(r)}{r}
$$

para:

$$
r\neq0
$$

En el origen se utiliza el límite correspondiente.

Para mínimos cuadrados:

$$
w_{\mathrm{LS}}(r)
=
1
$$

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

$$
\psi(r)
=
w(r)r
$$

---

### 6.7.12. Residuo normalizado

La robustez debe aplicarse a un residuo escalado por su incertidumbre.

Para un residuo vectorial:

$$
e_i
$$

se calcula:

$$
s_i
=
e_i^T
\Omega_i
e_i
$$

y:

$$
r_i
=
\sqrt{s_i}
$$

El valor:

$$
r_i
$$

es adimensional si la covarianza y las unidades son coherentes.

---

### 6.7.13. Blanqueado del residuo

Si:

$$
\Omega_i
=
L_i^TL_i
$$

el residuo blanqueado es:

$$
\tilde e_i
=
L_i e_i
$$

Entonces:

$$
s_i
=
\tilde e_i^T\tilde e_i
$$

y:

$$
r_i
=
\left\|
\tilde e_i
\right\|_2
$$

La función robusta debe trabajar sobre esta discrepancia normalizada.

---

### 6.7.14. Peso estadístico y peso robusto

La matriz de información representa confianza estadística:

$$
\Omega_i
$$

El peso robusto depende del residuo actual:

$$
w_i
$$

La información efectiva puede escribirse como:

$$
\Omega_i^{\mathrm{ef}}
=
w_i\Omega_i
$$

Ambos conceptos no son equivalentes.

---

### 6.7.15. Kernel de Huber

La pérdida de Huber es cuadrática cerca del origen y lineal para residuos grandes.

Para un umbral:

$$
\delta>0
$$

se define:

$$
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
$$

---

### 6.7.16. Influencia de Huber

La influencia es:

$$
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
$$

La influencia queda limitada por:

$$
\delta
$$

---

### 6.7.17. Peso de Huber

El peso es:

$$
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
$$

Ejemplo con:

$$
\delta=2.5
$$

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

$$
\rho_{\mathrm{Cauchy}}(r)
=
\frac{c^2}{2}
\log
\left(
1+\frac{r^2}{c^2}
\right)
$$

La influencia es:

$$
\psi_{\mathrm{Cauchy}}(r)
=
\frac{r}
{1+r^2/c^2}
$$

El peso es:

$$
w_{\mathrm{Cauchy}}(r)
=
\frac{1}
{1+r^2/c^2}
$$

---

### 6.7.21. Interpretación de Cauchy

Para residuos grandes:

$$
w_{\mathrm{Cauchy}}(r)
\rightarrow0
$$

La influencia disminuye.

Cauchy es más agresiva que Huber con outliers grandes.

También puede introducir mayor no linealidad.

---

### 6.7.22. Pérdida de Tukey

La pérdida biweight de Tukey tiene influencia nula fuera de un intervalo.

Para:

$$
|r|\le c
$$

su peso es:

$$
w_{\mathrm{Tukey}}(r)
=
\left(
1-\frac{r^2}{c^2}
\right)^2
$$

Para:

$$
|r|>c
$$

se cumple:

$$
w_{\mathrm{Tukey}}(r)
=
0
$$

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

$$
\rho_{\mathrm{GM}}(r)
=
\frac{r^2}
{2\left(
1+r^2/c^2
\right)}
$$

Su peso disminuye rápidamente para residuos grandes.

Es una función redescendente.

La influencia vuelve hacia cero cuando:

$$
|r|\rightarrow\infty
$$

---

### 6.7.25. Funciones redescendentes

Una función es redescendente cuando:

$$
\psi(r)
\rightarrow0
$$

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

$$
\delta
$$

o:

$$
c
$$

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

$$
r
=
\sqrt{e^T\Omega e}
$$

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

$$
e_i(Y\oplus\Delta Y)
\approx
e_i
+
J_i\Delta Y
$$

Con peso robusto:

$$
\tilde\Omega_i
=
w_i\Omega_i
$$

La Hessiana aproximada es:

$$
H
=
\sum_i
J_i^T
\tilde\Omega_i
J_i
$$

El gradiente es:

$$
g
=
\sum_i
J_i^T
\tilde\Omega_i
e_i
$$

---

### 6.7.32. Actualización de pesos

Los pesos dependen del estado actual.

$$
w_i
=
w
\left(
r_i(Y)
\right)
$$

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

$$
r_i>\tau
$$

Esto equivale a un peso binario:

$$
w_i
=
\begin{cases}
1,&r_i\le\tau\\
0,&r_i>\tau
\end{cases}
$$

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

$$
z_k
$$

debería conectarse a:

$$
l_m
$$

en lugar de:

$$
l_j
$$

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

$$
w
=
\frac{\delta}{r}
$$

si:

$$
r>\delta
$$

El factor sigue contribuyendo, pero con menor información efectiva.

---

### 6.7.39. Objetos dinámicos

Un objeto móvil puede generar observaciones coherentes durante varios instantes y después convertirse en outlier respecto a un mapa estático.

Las funciones robustas pueden reducir su influencia.

Sin embargo, un modelo explícito de objetos dinámicos suele ser preferible.

---

### 6.7.40. Switchable constraints

Las *switchable constraints* introducen una variable adicional:

$$
s_i
$$

que controla la activación del factor.

El residuo puede convertirse en:

$$
s_i e_i
$$

y se añade un prior que favorece:

$$
s_i\approx1
$$

Si el factor es incompatible, la optimización puede llevar:

$$
s_i\rightarrow0
$$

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

`<34_funciones_robustas.py>: se hará más adelante cuando se cree el código del apartado.`

El futuro script deberá comparar dos optimizaciones sobre el mismo grafo:

```text
optimización cuadrática

optimización robusta
```

El grafo deberá contener:

```text
una trayectoria real

una trayectoria inicial con deriva

restricciones de odometría correctas

un prior

un cierre de bucle correcto o referencias coherentes

una arista falsa deliberada
```

Una estructura didáctica posible será:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
│                         │
└──── cierre correcto ────┘

x1 ───── arista falsa ─── x5
```

La arista falsa deberá ser suficientemente fuerte para deformar la solución de mínimos cuadrados.

El escenario será determinista.

Las funciones previstas podrán ser:

```python
def normalizar_angulo():
    ...

def validar_pose():
    ...

def validar_trayectoria():
    ...

def validar_medicion_relativa():
    ...

def crear_covarianza_diagonal():
    ...

def calcular_matriz_informacion():
    ...

def pose_a_matriz_se2():
    ...

def matriz_a_pose_se2():
    ...

def componer_poses_se2():
    ...

def invertir_pose_se2():
    ...

def calcular_movimiento_relativo():
    ...

def aplicar_incremento_pose():
    ...

def crear_trayectoria_real():
    ...

def crear_odometria():
    ...

def integrar_odometria():
    ...

def crear_cierre_correcto():
    ...

def crear_arista_falsa():
    ...

def crear_grafo_robusto():
    ...

def obtener_estado():
    ...

def copiar_estado():
    ...

def calcular_residuo_prior():
    ...

def calcular_residuo_odometria():
    ...

def calcular_residuo_loop_closure():
    ...

def calcular_residuo_factor():
    ...

def calcular_jacobianos_numericos():
    ...

def calcular_error_mahalanobis():
    ...

def calcular_coste_cuadratico():
    ...

def calcular_perdida_huber():
    ...

def calcular_influencia_huber():
    ...

def calcular_peso_huber():
    ...

def calcular_perdida_cauchy():
    ...

def calcular_peso_cauchy():
    ...

def calcular_perdida_tukey():
    ...

def calcular_peso_tukey():
    ...

def calcular_perdida_geman_mcclure():
    ...

def calcular_peso_geman_mcclure():
    ...

def evaluar_kernel():
    ...

def crear_curvas_kernels():
    ...

def ensamblar_sistema_cuadratico():
    ...

def ensamblar_sistema_robusto():
    ...

def calcular_coste_total_cuadratico():
    ...

def calcular_coste_total_robusto():
    ...

def resolver_incremento_lm():
    ...

def optimizar_grafo_cuadratico():
    ...

def optimizar_grafo_robusto():
    ...

def calcular_metricas_trayectoria():
    ...

def calcular_metricas_residuos():
    ...

def calcular_metricas_pesos():
    ...

def analizar_factor_falso():
    ...

def comparar_soluciones():
    ...

def crear_resultado_funciones_robustas():
    ...

def crear_estado_animacion():
    ...

def crear_estados_animacion():
    ...

def validar_kernel_huber():
    ...

def validar_continuidad_huber():
    ...

def validar_pesos():
    ...

def validar_grafo():
    ...

def validar_sistemas():
    ...

def validar_optimizacion_cuadratica():
    ...

def validar_optimizacion_robusta():
    ...

def validar_comparacion():
    ...

def validar_resultados():
    ...
```

#### Trayectoria

El ejemplo deberá utilizar entre ocho y quince poses.

La trayectoria puede ser cerrada para que una falsa restricción tenga un efecto visual claro.

Debe incluir:

```text
trayectoria real

trayectoria odométrica inicial

solución sin robustez

solución con robustez
```

#### Aristas correctas

Las restricciones correctas incluirán:

- odometrías consecutivas;
- un prior sobre la primera pose;
- al menos un cierre de bucle correcto;
- matrices de información coherentes.

#### Arista falsa

La arista falsa deberá conectar dos poses que no satisfacen la medición indicada.

Debe guardar:

```text
identificador

poses conectadas

medición falsa

covarianza

Mahalanobis

peso robusto

coste cuadrático

coste robusto
```

#### Kernel principal

El kernel principal del experimento será Huber.

Para:

$$
r\le\delta
$$

se utilizará:

$$
\rho(r)
=
\frac{1}{2}r^2
$$

Para:

$$
r>\delta
$$

se utilizará:

$$
\rho(r)
=
\delta
\left(
r-\frac{1}{2}\delta
\right)
$$

El peso será:

$$
w(r)
=
\min
\left(
1,
\frac{\delta}{r}
\right)
$$

#### Comparación de kernels

Aunque la optimización principal use Huber, la gráfica deberá comparar:

```text
mínimos cuadrados

Huber

Cauchy

Tukey

Geman-McClure
```

Para cada kernel se calcularán:

```text
pérdida

influencia

peso
```

#### IRLS

En cada iteración robusta se deberá registrar:

```text
coste robusto antes

coste robusto después

coste cuadrático equivalente

RMSE de poses

Mahalanobis del falso factor

peso del falso factor

peso mínimo

peso medio

número de factores reducidos

damping

norma del incremento

paso aceptado
```

#### Sistema cuadrático

El sistema no robusto utilizará:

$$
H
=
\sum_i
J_i^T\Omega_iJ_i
$$

$$
g
=
\sum_i
J_i^T\Omega_ie_i
$$

#### Sistema robusto

El sistema robusto utilizará:

$$
H
=
\sum_i
J_i^T
\left(
w_i\Omega_i
\right)
J_i
$$

$$
g
=
\sum_i
J_i^T
\left(
w_i\Omega_i
\right)
e_i
$$

#### Métricas mínimas

El programa deberá calcular:

```text
coste inicial

coste cuadrático final sin robustez

coste robusto final

RMSE inicial de posiciones

RMSE final sin robustez

RMSE final con robustez

RMSE angular inicial

RMSE angular sin robustez

RMSE angular con robustez

residuo del falso factor

Mahalanobis del falso factor

peso inicial del falso factor

peso final del falso factor

peso medio de factores correctos

número de factores con peso reducido

desplazamiento máximo de una pose

deformación de la trayectoria

error del cierre correcto

iteraciones de cada método

convergencia
```

#### Comparaciones didácticas

El script deberá comparar:

```text
sin arista falsa

con arista falsa y mínimos cuadrados

con arista falsa y Huber

opcionalmente:
Cauchy, Tukey y Geman-McClure
```

La solución sin arista falsa servirá como referencia.

#### Validaciones

Se deberá comprobar:

- poses con dimensión tres;
- mediciones relativas válidas;
- ángulos normalizados;
- covarianzas simétricas;
- covarianzas definidas positivas;
- información igual a la inversa;
- grafo conectado;
- prior presente;
- arista falsa identificable;
- jacobianos con dimensiones correctas;
- Hessiana simétrica;
- gradiente finito;
- costes no negativos;
- pérdidas finitas;
- pesos finitos;
- pesos no negativos;
- peso de Huber en \((0,1]\);
- peso unitario bajo el umbral;
- peso decreciente sobre el umbral;
- continuidad de Huber;
- continuidad de su influencia;
- pérdida cuadrática recuperada cerca de cero;
- IRLS actualizando pesos;
- factores correctos conservando pesos próximos a uno;
- falso factor recibiendo menor peso;
- coste robusto disminuyendo;
- optimización cuadrática convergiendo;
- optimización robusta convergiendo;
- RMSE robusto menor que el cuadrático;
- trayectoria robusta más próxima a la referencia;
- arista falsa deformando la solución no robusta;
- resultado reproducible;
- curvas de kernels con dominio suficiente;
- imagen comparativa generada;
- estados suficientes para la animación.

Hasta que se cree el código, este subapartado permanecerá como marcador.

---

### 6.7.46. Resultado visual

`<34_funciones_robustas.png>: se hará más adelante cuando se cree el código del apartado.`

La futura imagen deberá contener, como mínimo, tres zonas.

#### Panel izquierdo: mínimos cuadrados sin robustez

Mostrará:

- trayectoria real;
- trayectoria inicial;
- solución cuadrática;
- aristas correctas;
- arista falsa;
- deformación producida por el outlier.

La arista falsa deberá distinguirse claramente.

#### Panel central: optimización robusta

Mostrará:

- misma trayectoria real;
- misma inicialización;
- solución robusta;
- aristas correctas;
- arista falsa atenuada;
- peso final del falso factor.

La comparación debe utilizar los mismos límites de ejes.

#### Panel derecho: funciones de penalización

Mostrará:

$$
\rho(r)
$$

para:

- mínimos cuadrados;
- Huber;
- Cauchy;
- Tukey;
- Geman-McClure.

También podrá incluir dos gráficas adicionales:

```text
influencia ψ(r)

peso w(r)
```

Una leyenda posible será:

| Elemento | Significado |
|---|---|
| Línea negra | Trayectoria real |
| Línea gris discontinua | Estimación inicial |
| Línea roja | Solución sin robustez |
| Línea verde | Solución robusta |
| Arista azul | Restricción correcta |
| Arista roja gruesa | Restricción falsa |
| Arista roja transparente | Restricción atenuada |
| Número junto a arista | Peso robusto |
| Curva parabólica | Mínimos cuadrados |
| Curva linealizada | Huber |
| Curva saturada | Kernel redescendente |

La imagen deberá permitir comparar directamente:

```text
misma arista falsa

mismo estado inicial

dos objetivos distintos

dos soluciones diferentes
```

El mensaje visual será:

```text
sin robustez:
el falso factor domina

con robustez:
el falso factor pierde peso

las restricciones coherentes
determinan la solución
```

---

### 6.7.47. Vídeo o demostración visual

`<Vídeo de 34_funciones_robustas.py>: se hará más adelante cuando se cree el código y la animación del apartado.`

En este apartado el vídeo es muy recomendable.

La secuencia propuesta será:

1. mostrar la trayectoria real;
2. crear las poses;
3. añadir las restricciones de odometría;
4. añadir el prior;
5. añadir el cierre correcto;
6. mostrar la estimación inicial;
7. calcular los residuos iniciales;
8. representar la pérdida cuadrática;
9. añadir la arista falsa;
10. destacar su gran Mahalanobis;
11. iniciar mínimos cuadrados;
12. mostrar la deformación de la trayectoria;
13. presentar el coste por factor;
14. identificar el falso factor dominante;
15. reiniciar desde la misma estimación;
16. introducir Huber;
17. mostrar el umbral;
18. convertir Mahalanobis en norma;
19. calcular el peso del falso factor;
20. reensamblar Hessiana y gradiente;
21. ejecutar una iteración IRLS;
22. actualizar la trayectoria;
23. recalcular residuos;
24. recalcular pesos;
25. repetir hasta convergencia;
26. comparar las soluciones;
27. mostrar el RMSE;
28. mostrar el peso final de cada factor;
29. dibujar la curva cuadrática;
30. dibujar Huber;
31. añadir Cauchy;
32. añadir Tukey;
33. añadir Geman-McClure;
34. comparar funciones de influencia;
35. comparar funciones de peso;
36. mostrar qué ocurre con un umbral grande;
37. mostrar qué ocurre con un umbral pequeño;
38. recordar que la robustez no corrige asociaciones;
39. relacionarlo con loop closures falsos;
40. mostrar el resumen final.

```text
INSERTAR VÍDEO DE LA ANIMACIÓN COMPLETA DE FUNCIONES ROBUSTAS AQUÍ
```

Durante la optimización no robusta podrán aparecer:

```text
iteración

coste cuadrático

RMSE de poses

residuo del falso factor

contribución del falso factor

norma del incremento
```

Durante IRLS podrán aparecer:

```text
coste robusto

peso del falso factor

peso medio de inliers

factores atenuados

damping

paso aceptado
```

La animación deberá mostrar que el falso factor conserva peso:

$$
w=1
$$

en mínimos cuadrados.

Con Huber, al superar el umbral:

$$
w
=
\frac{\delta}{r}
<
1
$$

La trayectoria no robusta se desplazará para reducir el falso cierre.

La trayectoria robusta permanecerá más próxima a la referencia.

El vídeo terminará mostrando simultáneamente:

```text
solución sin robustez

solución con robustez

arista falsa

pesos finales

curvas de penalización

RMSE comparativo

coste por factores
```

El mensaje final será:

```text
mínimos cuadrados
confía plenamente en cada factor

una medición falsa
puede dominar el resultado

las funciones robustas
reducen su influencia

pero la asociación falsa
debe seguir siendo detectada
y rechazada cuando sea posible
```

---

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