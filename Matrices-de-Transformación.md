# Matrices de Transformación y Transformaciones Homogéneas

# Índice

- [0. Introducción](#0-introducción)

- [1. Multiplicación de matrices y transformaciones lineales](#1-multiplicación-de-matrices-y-transformaciones-lineales)

- [2. Transformaciones básicas no homogéneas en 2D](#2-transformaciones-básicas-no-homogéneas-en-2d)
  - [2.1 Traslación en 2D](#21-traslación-en-2d)
  - [2.2 Rotación en 2D](#22-rotación-en-2d)
  - [2.3 Escalado en 2D](#23-escalado-en-2d)

- [3. Transformaciones básicas no homogéneas en 3D](#3-transformaciones-básicas-no-homogéneas-en-3d)
  - [3.1 Traslación en 3D](#31-traslación-en-3d)
  - [3.2 Rotación en 3D](#32-rotación-en-3d)
  - [3.3 Escalado en 3D](#33-escalado-en-3d)

- [4. Problema: no todas las transformaciones son lineales](#4-problema-no-todas-las-transformaciones-son-lineales)

- [5. Coordenadas homogéneas y matrices homogéneas](#5-coordenadas-homogéneas-y-matrices-homogéneas)
  - [5.1 Coordenadas homogéneas en 2D](#51-coordenadas-homogéneas-en-2d)
  - [5.2 Coordenadas homogéneas en 3D](#52-coordenadas-homogéneas-en-3d)
  - [5.3 ¿Por qué se pone un 1?](#53-por-qué-se-pone-un-1)
  - [5.4 ¿Qué significa que la última coordenada sea 0?](#54-qué-significa-que-la-última-coordenada-sea-0)
  - [5.5 Matrices homogéneas en 2D](#55-matrices-homogéneas-en-2d)
  - [5.6 Matrices homogéneas en 3D](#56-matrices-homogéneas-en-3d)
  - [5.7 Concatenación de transformaciones homogéneas](#57-concatenación-de-transformaciones-homogéneas)

- [6. Afinidades y homografías](#6-afinidades-y-homografías)
  - [6.1 Transformación euclídea o rígida](#61-transformación-euclídea-o-rígida)
  - [6.2 Transformación de similitud](#62-transformación-de-similitud)
  - [6.3 Transformación afín](#63-transformación-afín)
  - [6.4 Homografía](#64-homografía)

- [7. Resumen final](#7-resumen-final)

---

# 0. Introducción

En geometría, gráficos por computador, robótica y visión por computador es muy habitual transformar puntos entre distintos sistemas de coordenadas.

Por ejemplo, podemos querer:

- mover un punto,
- rotarlo,
- escalarlo,
- cambiarlo de sistema de referencia,
- deformar una figura,
- proyectar una imagen sobre otra,
- transformar coordenadas 3D en coordenadas de cámara.

La idea fundamental es que muchas de estas operaciones pueden representarse mediante **matrices**.

Un punto 2D se suele representar como:

$$
p =
\begin{bmatrix}
x \\
y
\end{bmatrix}
$$

y un punto 3D como:

$$
P =
\begin{bmatrix}
X \\
Y \\
Z
\end{bmatrix}
$$

A partir de aquí, una transformación intenta obtener nuevas coordenadas a partir de las anteriores:

$$
p_1 \rightarrow p_2
$$

o, en 3D:

$$
P_1 \rightarrow P_2
$$

Por ejemplo:

$$
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
\rightarrow
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
$$

La pregunta es:

> ¿Podemos escribir estas transformaciones mediante matrices?

La respuesta corta es:

- Algunas sí se pueden escribir directamente como una matriz normal.
- Otras, como la traslación, no se pueden escribir como una matriz lineal pura en las coordenadas originales.
- Para solucionarlo se usan **coordenadas homogéneas**, que añaden una dimensión extra.

---

# 1. Multiplicación de matrices y transformaciones lineales

Antes de hablar de traslaciones, rotaciones o escalados, conviene entender qué significa multiplicar una matriz por un vector.

Supongamos una matriz 2D general:

$$
A =
\begin{bmatrix}
a & b \\
c & d
\end{bmatrix}
$$

y un punto:

$$
p_1 =
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

Al multiplicar:

$$
p_2 = A p_1
$$

obtenemos:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
a & b \\
c & d
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

La multiplicación se calcula fila por columna:

$$
x_2 = a x_1 + b y_1
$$

$$
y_2 = c x_1 + d y_1
$$

Por tanto, la matriz:

$$
A =
\begin{bmatrix}
a & b \\
c & d
\end{bmatrix}
$$

representa el sistema:

$$
\left\{
\begin{array}{l}
x_2 = a x_1 + b y_1 \\
y_2 = c x_1 + d y_1
\end{array}
\right.
$$

Es decir, una matriz transforma un vector original en otro vector nuevo.

---

## Ejemplo numérico

Sea:

$$
A =
\begin{bmatrix}
2 & -1 \\
3 & 4
\end{bmatrix}
$$

y:

$$
p_1 =
\begin{bmatrix}
5 \\
2
\end{bmatrix}
$$

Entonces:

$$
p_2 =
A p_1
=
\begin{bmatrix}
2 & -1 \\
3 & 4
\end{bmatrix}
\begin{bmatrix}
5 \\
2
\end{bmatrix}
$$

Calculamos:

$$
x_2 = 2 \cdot 5 + (-1) \cdot 2 = 10 - 2 = 8
$$

$$
y_2 = 3 \cdot 5 + 4 \cdot 2 = 15 + 8 = 23
$$

Por tanto:

$$
p_2 =
\begin{bmatrix}
8 \\
23
\end{bmatrix}
$$

---

## Interpretación geométrica

Una matriz puede entenderse como una transformación del espacio.

Por ejemplo, puede:

- rotar vectores,
- escalar vectores,
- deformar ejes,
- cambiar una base,
- combinar varias coordenadas.

Una transformación de la forma:

$$
p_2 = A p_1
$$

es una **transformación lineal**.

Una transformación lineal cumple:

$$
f(p + q) = f(p) + f(q)
$$

y:

$$
f(\lambda p) = \lambda f(p)
$$

para cualquier escalar $\lambda$.

De forma equivalente:

$$
f(\alpha p + \beta q) = \alpha f(p) + \beta f(q)
$$

Esto se conoce como **principio de superposición**.

Una consecuencia muy importante es que una transformación lineal siempre deja fijo el origen:

$$
f(0) = A0 = 0
$$

Es decir, con una matriz lineal normal no se puede mover el origen.

Esto será clave para entender por qué la traslación es problemática.

**Insertar imagen del PDF, página 14: interpretación de una matriz como transformación lineal de vectores y como combinación de columnas.**

**Insertar imagen del PDF, página 15: explicación de linealidad y principio de superposición.**

---

# 2. Transformaciones básicas no homogéneas en 2D

En 2D trabajamos con puntos:

$$
p =
\begin{bmatrix}
x \\
y
\end{bmatrix}
$$

Las transformaciones básicas más importantes son:

- traslación,
- rotación,
- escalado.

Primero las veremos usando coordenadas normales, es decir, **sin coordenadas homogéneas**.

---

# 2.1 Traslación en 2D

Una traslación mueve un punto una cierta cantidad en cada eje.

Si el punto original es:

$$
p_1 =
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

y queremos trasladarlo:

$$
\Delta x
$$

en el eje $x$ y:

$$
\Delta y
$$

en el eje $y$, entonces:

$$
x_2 = x_1 + \Delta x
$$

$$
y_2 = y_1 + \Delta y
$$

En forma vectorial:

$$
p_2 = p_1 + t
$$

donde:

$$
t =
\begin{bmatrix}
\Delta x \\
\Delta y
\end{bmatrix}
$$

Por tanto:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
+
\begin{bmatrix}
\Delta x \\
\Delta y
\end{bmatrix}
$$

También puede escribirse usando una matriz identidad:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 \\
0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
+
\begin{bmatrix}
\Delta x \\
\Delta y
\end{bmatrix}
$$

Es decir:

$$
p_2 = I p_1 + t
$$

donde:

$$
I =
\begin{bmatrix}
1 & 0 \\
0 & 1
\end{bmatrix}
$$

La matriz identidad no cambia el punto. El cambio lo introduce el vector $t$.

Esto ya nos indica un problema:

> La traslación no se puede representar únicamente como $p_2 = A p_1$ usando una matriz 2x2.

Necesitamos una suma externa.

---

## Ejemplo numérico de traslación en 2D

Sea:

$$
p_1 =
\begin{bmatrix}
3 \\
2
\end{bmatrix}
$$

y una traslación:

$$
t =
\begin{bmatrix}
5 \\
-1
\end{bmatrix}
$$

Entonces:

$$
p_2 = p_1 + t
$$

$$
p_2 =
\begin{bmatrix}
3 \\
2
\end{bmatrix}
+
\begin{bmatrix}
5 \\
-1
\end{bmatrix}
=
\begin{bmatrix}
8 \\
1
\end{bmatrix}
$$

El punto $(3,2)$ se ha movido a $(8,1)$.

---

# 2.2 Rotación en 2D

Una rotación cambia la orientación de un punto alrededor del origen.

En este apartado usaremos la convención habitual cuando se interpreta como **cambio de sistema de coordenadas** o rotación pasiva del sistema de referencia.

Con esta convención:

$$
x_2 = \cos(\alpha)x_1 + \sin(\alpha)y_1
$$

$$
y_2 = -\sin(\alpha)x_1 + \cos(\alpha)y_1
$$

Si escribimos esto en forma matricial:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) \\
-\sin(\alpha) & \cos(\alpha)
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

Por tanto, la matriz de rotación es:

$$
R(\alpha) =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) \\
-\sin(\alpha) & \cos(\alpha)
\end{bmatrix}
$$

Entonces:

$$
p_2 = R(\alpha)p_1
$$

---

## Nota sobre el signo de la rotación

Existe otra convención muy común, llamada **rotación activa**, en la que se rota el punto dentro de un sistema fijo. En ese caso se suele usar:

$$
R_{activa}(\alpha) =
\begin{bmatrix}
\cos(\alpha) & -\sin(\alpha) \\
\sin(\alpha) & \cos(\alpha)
\end{bmatrix}
$$

Ambas matrices están relacionadas por transposición:

$$
R_{pasiva}(\alpha) = R_{activa}(\alpha)^T
$$

En esta página se usará principalmente la convención:

$$
R(\alpha) =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) \\
-\sin(\alpha) & \cos(\alpha)
\end{bmatrix}
$$

porque es la que aparece cuando expresamos un mismo punto en un sistema de coordenadas rotado.

---

## Ejemplo numérico de rotación en 2D

Sea:

$$
p_1 =
\begin{bmatrix}
2 \\
1
\end{bmatrix}
$$

y una rotación de:

$$
\alpha = 90^\circ
$$

Sabemos que:

$$
\cos(90^\circ) = 0
$$

$$
\sin(90^\circ) = 1
$$

Por tanto:

$$
R(90^\circ) =
\begin{bmatrix}
0 & 1 \\
-1 & 0
\end{bmatrix}
$$

Aplicamos la transformación:

$$
p_2 =
\begin{bmatrix}
0 & 1 \\
-1 & 0
\end{bmatrix}
\begin{bmatrix}
2 \\
1
\end{bmatrix}
$$

Calculamos:

$$
x_2 = 0 \cdot 2 + 1 \cdot 1 = 1
$$

$$
y_2 = -1 \cdot 2 + 0 \cdot 1 = -2
$$

Por tanto:

$$
p_2 =
\begin{bmatrix}
1 \\
-2
\end{bmatrix}
$$

---

## Ejemplo con rotación de -90 grados

Si:

$$
\alpha = -90^\circ
$$

entonces:

$$
\cos(-90^\circ) = 0
$$

$$
\sin(-90^\circ) = -1
$$

Por tanto:

$$
R(-90^\circ) =
\begin{bmatrix}
0 & -1 \\
1 & 0
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
0 & -1 \\
1 & 0
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = -y_1
$$

$$
y_2 = x_1
$$

Es decir:

$$
(x_1,y_1) \rightarrow (-y_1,x_1)
$$

**Insertar imagen del PDF, página 20: ejemplo de traslación y rotación de un sistema de coordenadas 2D.**

---

# 2.3 Escalado en 2D

Un escalado multiplica cada coordenada por un factor.

Si escalamos el eje $x$ por un factor $a$ y el eje $y$ por un factor $b$:

$$
x_2 = a x_1
$$

$$
y_2 = b y_1
$$

En forma matricial:

$$
\begin{bmatrix}
x_2 \\
y_2
\end{bmatrix}
=
\begin{bmatrix}
a & 0 \\
0 & b
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1
\end{bmatrix}
$$

La matriz de escalado es:

$$
S =
\begin{bmatrix}
a & 0 \\
0 & b
\end{bmatrix}
$$

Entonces:

$$
p_2 = S p_1
$$

---

## Escalado uniforme y no uniforme

Si:

$$
a = b
$$

el escalado es **uniforme**. La figura cambia de tamaño, pero no se deforma.

Por ejemplo:

$$
S =
\begin{bmatrix}
2 & 0 \\
0 & 2
\end{bmatrix}
$$

duplica el tamaño en ambas direcciones.

Si:

$$
a \neq b
$$

el escalado es **no uniforme**. La figura se estira más en un eje que en otro.

Por ejemplo:

$$
S =
\begin{bmatrix}
2 & 0 \\
0 & 0.5
\end{bmatrix}
$$

duplica el eje $x$ y reduce a la mitad el eje $y$.

---

## Ejemplo numérico de escalado en 2D

Sea:

$$
p_1 =
\begin{bmatrix}
3 \\
4
\end{bmatrix}
$$

y:

$$
S =
\begin{bmatrix}
2 & 0 \\
0 & 0.5
\end{bmatrix}
$$

Entonces:

$$
p_2 =
\begin{bmatrix}
2 & 0 \\
0 & 0.5
\end{bmatrix}
\begin{bmatrix}
3 \\
4
\end{bmatrix}
$$

Calculamos:

$$
x_2 = 2 \cdot 3 + 0 \cdot 4 = 6
$$

$$
y_2 = 0 \cdot 3 + 0.5 \cdot 4 = 2
$$

Por tanto:

$$
p_2 =
\begin{bmatrix}
6 \\
2
\end{bmatrix}
$$

---

# 3. Transformaciones básicas no homogéneas en 3D

En 3D trabajamos con puntos:

$$
P =
\begin{bmatrix}
X \\
Y \\
Z
\end{bmatrix}
$$

Igual que en 2D, podemos definir:

- traslación,
- rotación,
- escalado.

---

# 3.1 Traslación en 3D

Una traslación en 3D mueve un punto en los tres ejes.

Si el punto original es:

$$
P_1 =
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1
\end{bmatrix}
$$

y trasladamos:

$$
\Delta X,\Delta Y,\Delta Z
$$

entonces:

$$
X_2 = X_1 + \Delta X
$$

$$
Y_2 = Y_1 + \Delta Y
$$

$$
Z_2 = Z_1 + \Delta Z
$$

En forma vectorial:

$$
P_2 = P_1 + t
$$

donde:

$$
t =
\begin{bmatrix}
\Delta X \\
\Delta Y \\
\Delta Z
\end{bmatrix}
$$

También podemos escribirlo como:

$$
P_2 = I P_1 + t
$$

donde:

$$
I =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Por tanto:

$$
\begin{bmatrix}
X_2 \\
Y_2 \\
Z_2
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1
\end{bmatrix}
+
\begin{bmatrix}
\Delta X \\
\Delta Y \\
\Delta Z
\end{bmatrix}
$$

Al igual que en 2D, la traslación 3D no es una transformación lineal pura, porque necesita una suma externa.

---

## Ejemplo numérico de traslación en 3D

Sea:

$$
P_1 =
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

y:

$$
t =
\begin{bmatrix}
4 \\
-1 \\
2
\end{bmatrix}
$$

Entonces:

$$
P_2 = P_1 + t
$$

$$
P_2 =
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
+
\begin{bmatrix}
4 \\
-1 \\
2
\end{bmatrix}
=
\begin{bmatrix}
5 \\
1 \\
5
\end{bmatrix}
$$

---

# 3.2 Rotación en 3D

En 3D, una rotación puede hacerse alrededor de cualquiera de los tres ejes:

- eje $X$,
- eje $Y$,
- eje $Z$.

Una rotación 3D se representa mediante una matriz:

$$
R \in \mathbb{R}^{3 \times 3}
$$

y transforma un punto así:

$$
P_2 = R P_1
$$

Una matriz de rotación cumple dos propiedades importantes:

$$
R^T R = R R^T = I
$$

y:

$$
\det(R) = 1
$$

La primera propiedad indica que la inversa de una matriz de rotación es su traspuesta:

$$
R^{-1} = R^T
$$

La segunda indica que no invierte el sistema de coordenadas, solo lo rota.

---

## Rotación alrededor del eje Z

Usando una convención pasiva equivalente a la usada en 2D:

$$
R_z(\alpha) =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & 0 \\
-\sin(\alpha) & \cos(\alpha) & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Entonces:

$$
\begin{bmatrix}
X_2 \\
Y_2 \\
Z_2
\end{bmatrix}
=
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & 0 \\
-\sin(\alpha) & \cos(\alpha) & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1
\end{bmatrix}
$$

El eje $Z$ no cambia, porque estamos rotando en el plano $XY$.

---

## Rotación alrededor del eje X

$$
R_x(\alpha) =
\begin{bmatrix}
1 & 0 & 0 \\
0 & \cos(\alpha) & \sin(\alpha) \\
0 & -\sin(\alpha) & \cos(\alpha)
\end{bmatrix}
$$

---

## Rotación alrededor del eje Y

$$
R_y(\alpha) =
\begin{bmatrix}
\cos(\alpha) & 0 & -\sin(\alpha) \\
0 & 1 & 0 \\
\sin(\alpha) & 0 & \cos(\alpha)
\end{bmatrix}
$$

---

## Ejemplo numérico de rotación 3D alrededor de Z

Sea:

$$
P_1 =
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

y una rotación de:

$$
\alpha = 90^\circ
$$

alrededor del eje $Z$.

Como:

$$
\cos(90^\circ) = 0
$$

$$
\sin(90^\circ) = 1
$$

tenemos:

$$
R_z(90^\circ) =
\begin{bmatrix}
0 & 1 & 0 \\
-1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicamos:

$$
P_2 =
R_z(90^\circ)P_1
$$

$$
P_2 =
\begin{bmatrix}
0 & 1 & 0 \\
-1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

Calculamos:

$$
X_2 = 0 \cdot 1 + 1 \cdot 2 + 0 \cdot 3 = 2
$$

$$
Y_2 = -1 \cdot 1 + 0 \cdot 2 + 0 \cdot 3 = -1
$$

$$
Z_2 = 0 \cdot 1 + 0 \cdot 2 + 1 \cdot 3 = 3
$$

Por tanto:

$$
P_2 =
\begin{bmatrix}
2 \\
-1 \\
3
\end{bmatrix}
$$

---

# 3.3 Escalado en 3D

Un escalado 3D multiplica cada coordenada por un factor.

Si los factores son:

$$
a,b,c
$$

entonces:

$$
X_2 = aX_1
$$

$$
Y_2 = bY_1
$$

$$
Z_2 = cZ_1
$$

En forma matricial:

$$
\begin{bmatrix}
X_2 \\
Y_2 \\
Z_2
\end{bmatrix}
=
\begin{bmatrix}
a & 0 & 0 \\
0 & b & 0 \\
0 & 0 & c
\end{bmatrix}
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1
\end{bmatrix}
$$

La matriz de escalado 3D es:

$$
S =
\begin{bmatrix}
a & 0 & 0 \\
0 & b & 0 \\
0 & 0 & c
\end{bmatrix}
$$

---

## Ejemplo numérico de escalado en 3D

Sea:

$$
P_1 =
\begin{bmatrix}
2 \\
4 \\
5
\end{bmatrix}
$$

y:

$$
S =
\begin{bmatrix}
2 & 0 & 0 \\
0 & 0.5 & 0 \\
0 & 0 & 3
\end{bmatrix}
$$

Entonces:

$$
P_2 =
S P_1
$$

$$
P_2 =
\begin{bmatrix}
2 & 0 & 0 \\
0 & 0.5 & 0 \\
0 & 0 & 3
\end{bmatrix}
\begin{bmatrix}
2 \\
4 \\
5
\end{bmatrix}
$$

Calculamos:

$$
X_2 = 2 \cdot 2 = 4
$$

$$
Y_2 = 0.5 \cdot 4 = 2
$$

$$
Z_2 = 3 \cdot 5 = 15
$$

Por tanto:

$$
P_2 =
\begin{bmatrix}
4 \\
2 \\
15
\end{bmatrix}
$$

---

# 4. Problema: no todas las transformaciones son lineales

Hasta ahora hemos visto que rotación y escalado se pueden escribir como:

$$
p_2 = A p_1
$$

Por ejemplo:

$$
p_2 = R p_1
$$

o:

$$
p_2 = S p_1
$$

Sin embargo, una traslación necesita:

$$
p_2 = p_1 + t
$$

o, de forma más general:

$$
p_2 = A p_1 + t
$$

Esto ya no es una transformación lineal pura, sino una **transformación afín**.

---

## ¿Por qué una traslación no es lineal?

Una transformación lineal debe cumplir:

$$
f(0) = 0
$$

Pero una traslación cumple:

$$
f(p) = p + t
$$

Si evaluamos en el origen:

$$
f(0) = 0 + t = t
$$

Si:

$$
t \neq 0
$$

entonces:

$$
f(0) \neq 0
$$

Por tanto, una traslación no es lineal.

---

## Ejemplo numérico

Sea la traslación:

$$
t =
\begin{bmatrix}
2 \\
3
\end{bmatrix}
$$

y:

$$
f(p) = p + t
$$

Evaluamos el origen:

$$
p =
\begin{bmatrix}
0 \\
0
\end{bmatrix}
$$

Entonces:

$$
f(p) =
\begin{bmatrix}
0 \\
0
\end{bmatrix}
+
\begin{bmatrix}
2 \\
3
\end{bmatrix}
=
\begin{bmatrix}
2 \\
3
\end{bmatrix}
$$

El origen se ha movido.

Pero una matriz lineal normal siempre cumple:

$$
A
\begin{bmatrix}
0 \\
0
\end{bmatrix}
=
\begin{bmatrix}
0 \\
0
\end{bmatrix}
$$

Por eso no existe una matriz 2x2 que represente una traslación pura para todos los puntos.

---

## Problema al concatenar transformaciones sin coordenadas homogéneas

Supongamos que tenemos dos transformaciones afines:

Primera transformación:

$$
p_2 = A_1p_1 + t_1
$$

Segunda transformación:

$$
p_3 = A_2p_2 + t_2
$$

Sustituimos $p_2$ dentro de la segunda:

$$
p_3 = A_2(A_1p_1 + t_1) + t_2
$$

Distribuimos:

$$
p_3 = A_2A_1p_1 + A_2t_1 + t_2
$$

Esto se puede escribir como:

$$
p_3 = A_3p_1 + t_3
$$

donde:

$$
A_3 = A_2A_1
$$

y:

$$
t_3 = A_2t_1 + t_2
$$

Es decir, sí podemos componer la transformación, pero tenemos que ir arrastrando dos objetos:

- una matriz $A$,
- un vector $t$.

No podemos representarlo todo como una única multiplicación matricial de la forma:

$$
p_3 = Mp_1
$$

usando únicamente matrices 2x2 sobre puntos 2D.

---

## Ejemplo de concatenación sin homogéneas

Sea:

$$
p_1 =
\begin{bmatrix}
1 \\
2
\end{bmatrix}
$$

Primero aplicamos una traslación:

$$
t_1 =
\begin{bmatrix}
3 \\
1
\end{bmatrix}
$$

Entonces:

$$
p_2 = p_1 + t_1
$$

$$
p_2 =
\begin{bmatrix}
1 \\
2
\end{bmatrix}
+
\begin{bmatrix}
3 \\
1
\end{bmatrix}
=
\begin{bmatrix}
4 \\
3
\end{bmatrix}
$$

Luego aplicamos un escalado:

$$
S =
\begin{bmatrix}
2 & 0 \\
0 & 2
\end{bmatrix}
$$

Entonces:

$$
p_3 = S p_2
$$

$$
p_3 =
\begin{bmatrix}
2 & 0 \\
0 & 2
\end{bmatrix}
\begin{bmatrix}
4 \\
3
\end{bmatrix}
=
\begin{bmatrix}
8 \\
6
\end{bmatrix}
$$

Si queremos expresar todo de golpe:

$$
p_3 = S(p_1 + t_1)
$$

$$
p_3 = Sp_1 + St_1
$$

El término $St_1$ es una suma externa.

Por tanto, no tenemos simplemente:

$$
p_3 = Mp_1
$$

sino:

$$
p_3 = Mp_1 + b
$$

Este es el problema que solucionan las coordenadas homogéneas.

---

# 5. Coordenadas homogéneas y matrices homogéneas

La idea de las coordenadas homogéneas es añadir una dimensión extra al punto.

En vez de trabajar con:

$$
p =
\begin{bmatrix}
x \\
y
\end{bmatrix}
\in \mathbb{R}^2
$$

trabajamos con:

$$
\tilde{p} =
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
\in \mathbb{R}^3
$$

Ese punto con una coordenada extra se llama **punto en coordenadas homogéneas**.

La ventaja es que transformaciones que antes necesitaban una suma externa ahora pueden escribirse como una única multiplicación matricial.

---

# 5.1 Coordenadas homogéneas en 2D

Un punto cartesiano 2D:

$$
p =
\begin{bmatrix}
x \\
y
\end{bmatrix}
$$

se representa en coordenadas homogéneas como:

$$
\tilde{p} =
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

Pero esta no es la única representación posible.

En coordenadas homogéneas, los vectores:

$$
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

y:

$$
\begin{bmatrix}
\lambda x \\
\lambda y \\
\lambda
\end{bmatrix}
$$

representan el mismo punto cartesiano, siempre que:

$$
\lambda \neq 0
$$

Es decir:

$$
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
\equiv
\begin{bmatrix}
\lambda x \\
\lambda y \\
\lambda
\end{bmatrix}
$$

Para volver de coordenadas homogéneas a coordenadas cartesianas, se divide entre la última coordenada.

Si:

$$
\tilde{p} =
\begin{bmatrix}
a \\
b \\
c
\end{bmatrix}
$$

entonces el punto cartesiano es:

$$
p =
\begin{bmatrix}
a/c \\
b/c
\end{bmatrix}
$$

siempre que:

$$
c \neq 0
$$

---

## Ejemplo numérico

Los siguientes vectores homogéneos representan el mismo punto:

$$
\begin{bmatrix}
2 \\
3 \\
1
\end{bmatrix}
$$

$$
\begin{bmatrix}
4 \\
6 \\
2
\end{bmatrix}
$$

$$
\begin{bmatrix}
10 \\
15 \\
5
\end{bmatrix}
$$

Comprobamos:

$$
\begin{bmatrix}
4 \\
6 \\
2
\end{bmatrix}
\rightarrow
\begin{bmatrix}
4/2 \\
6/2
\end{bmatrix}
=
\begin{bmatrix}
2 \\
3
\end{bmatrix}
$$

y:

$$
\begin{bmatrix}
10 \\
15 \\
5
\end{bmatrix}
\rightarrow
\begin{bmatrix}
10/5 \\
15/5
\end{bmatrix}
=
\begin{bmatrix}
2 \\
3
\end{bmatrix}
$$

Por tanto:

$$
\begin{bmatrix}
2 \\
3 \\
1
\end{bmatrix}
\equiv
\begin{bmatrix}
4 \\
6 \\
2
\end{bmatrix}
\equiv
\begin{bmatrix}
10 \\
15 \\
5
\end{bmatrix}
$$

---

# 5.2 Coordenadas homogéneas en 3D

En 3D ocurre lo mismo.

Un punto cartesiano:

$$
P =
\begin{bmatrix}
X \\
Y \\
Z
\end{bmatrix}
$$

se representa como:

$$
\tilde{P} =
\begin{bmatrix}
X \\
Y \\
Z \\
1
\end{bmatrix}
$$

De forma general:

$$
\tilde{P} =
\begin{bmatrix}
\lambda X \\
\lambda Y \\
\lambda Z \\
\lambda
\end{bmatrix}
$$

representa el mismo punto, siempre que:

$$
\lambda \neq 0
$$

Para volver a coordenadas cartesianas:

$$
\begin{bmatrix}
A \\
B \\
C \\
D
\end{bmatrix}
\rightarrow
\begin{bmatrix}
A/D \\
B/D \\
C/D
\end{bmatrix}
$$

siempre que:

$$
D \neq 0
$$

---

## Ejemplo numérico en 3D

El punto:

$$
P =
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

puede representarse como:

$$
\tilde{P} =
\begin{bmatrix}
1 \\
2 \\
3 \\
1
\end{bmatrix}
$$

Pero también como:

$$
\tilde{P} =
\begin{bmatrix}
2 \\
4 \\
6 \\
2
\end{bmatrix}
$$

Al dividir entre la última coordenada:

$$
\begin{bmatrix}
2/2 \\
4/2 \\
6/2
\end{bmatrix}
=
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

---

# 5.3 ¿Por qué se pone un 1?

Cuando pasamos de coordenadas cartesianas a homogéneas, solemos escribir:

$$
\begin{bmatrix}
x \\
y
\end{bmatrix}
\rightarrow
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

La última coordenada podría ser cualquier $\lambda \neq 0$, pero se elige $1$ por comodidad.

Esto se debe a que:

$$
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

ya representa directamente el punto cartesiano $(x,y)$ sin tener que dividir.

En cambio, si usamos:

$$
\begin{bmatrix}
2x \\
2y \\
2
\end{bmatrix}
$$

también representa el mismo punto, pero hay que dividir entre $2$ para volver a las coordenadas originales.

Por tanto, poner un $1$ es elegir el representante más sencillo de todos los equivalentes.

---

## ¿Por qué ampliar la dimensión soluciona el problema?

El problema de la traslación era que necesitábamos:

$$
p_2 = A p_1 + t
$$

Es decir, teníamos una multiplicación más una suma.

Al pasar a coordenadas homogéneas, añadimos una coordenada constante igual a $1$:

$$
\tilde{p}_1 =
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

Ahora podemos construir una matriz:

$$
T =
\begin{bmatrix}
A & t \\
0 & 1
\end{bmatrix}
$$

En 2D, esto significa:

$$
T =
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Al multiplicar:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = ax_1 + by_1 + t_x
$$

$$
y_2 = cx_1 + dy_1 + t_y
$$

$$
1 = 1
$$

La traslación aparece porque multiplicamos $t_x$ y $t_y$ por la coordenada extra, que vale $1$.

Por eso la última coordenada es tan útil: permite convertir una suma externa en parte de una multiplicación matricial.

---

**Insertar imagen del PDF, página 23: coordenadas homogéneas en 3D, equivalencia con $\lambda$ y división por la cuarta coordenada.**

**Insertar imagen del PDF, página 25: reglas de uso de coordenadas homogéneas, paso de inhomogéneas a homogéneas, transformación matricial y vuelta dividiendo por la última coordenada.**

---

# 5.4 ¿Qué significa que la última coordenada sea 0?

En coordenadas homogéneas, un punto 2D normal tiene la forma:

$$
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

o, de forma general:

$$
\begin{bmatrix}
\lambda x \\
\lambda y \\
\lambda
\end{bmatrix}
$$

con:

$$
\lambda \neq 0
$$

Pero también pueden aparecer vectores homogéneos con última coordenada igual a cero:

$$
\begin{bmatrix}
a \\
b \\
0
\end{bmatrix}
$$

En ese caso no podemos volver a coordenadas cartesianas dividiendo entre la última coordenada, porque tendríamos que dividir entre cero.

Entonces:

$$
\begin{bmatrix}
a \\
b \\
0
\end{bmatrix}
$$

no representa un punto finito, sino un **punto en el infinito**.

En geometría, un punto en el infinito representa una **dirección**.

Por ejemplo:

$$
\begin{bmatrix}
1 \\
0 \\
0
\end{bmatrix}
$$

representa la dirección horizontal.

Y:

$$
\begin{bmatrix}
0 \\
1 \\
0
\end{bmatrix}
$$

representa la dirección vertical.

---

## ¿Para qué sirve esto?

Sirve para distinguir entre:

- puntos,
- direcciones o vectores.

Un punto tiene última coordenada $1$:

$$
\tilde{p} =
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

Una dirección tiene última coordenada $0$:

$$
\tilde{v} =
\begin{bmatrix}
v_x \\
v_y \\
0
\end{bmatrix}
$$

Esto es útil porque una traslación debe afectar a los puntos, pero no a las direcciones.

Veámoslo.

Sea una matriz homogénea de traslación 2D:

$$
T =
\begin{bmatrix}
1 & 0 & t_x \\
0 & 1 & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicada a un punto:

$$
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

da:

$$
T
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
=
\begin{bmatrix}
x + t_x \\
y + t_y \\
1
\end{bmatrix}
$$

La traslación afecta al punto.

Pero aplicada a una dirección:

$$
\begin{bmatrix}
v_x \\
v_y \\
0
\end{bmatrix}
$$

da:

$$
T
\begin{bmatrix}
v_x \\
v_y \\
0
\end{bmatrix}
=
\begin{bmatrix}
v_x \\
v_y \\
0
\end{bmatrix}
$$

La dirección no se traslada.

Esto tiene sentido geométrico: mover el origen no cambia una dirección.

---

# 5.5 Matrices homogéneas en 2D

En 2D, una matriz homogénea tiene tamaño:

$$
3 \times 3
$$

La forma general para una transformación afín 2D es:

$$
H =
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicada a un punto homogéneo:

$$
\tilde{p}_1 =
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

produce:

$$
\tilde{p}_2 =
H\tilde{p}_1
$$

es decir:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

Al multiplicar:

$$
x_2 = ax_1 + by_1 + t_x
$$

$$
y_2 = cx_1 + dy_1 + t_y
$$

$$
1 = 1
$$

Esta matriz puede contener:

- rotación,
- escalado,
- cizalla,
- traslación.

---

## Traslación homogénea 2D

La matriz homogénea de traslación es:

$$
T =
\begin{bmatrix}
1 & 0 & \Delta x \\
0 & 1 & \Delta y \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 & \Delta x \\
0 & 1 & \Delta y \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = x_1 + \Delta x
$$

$$
y_2 = y_1 + \Delta y
$$

---

## Rotación homogénea 2D

La matriz homogénea de rotación es:

$$
R_h(\alpha) =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & 0 \\
-\sin(\alpha) & \cos(\alpha) & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & 0 \\
-\sin(\alpha) & \cos(\alpha) & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = \cos(\alpha)x_1 + \sin(\alpha)y_1
$$

$$
y_2 = -\sin(\alpha)x_1 + \cos(\alpha)y_1
$$

---

## Escalado homogéneo 2D

La matriz homogénea de escalado es:

$$
S_h =
\begin{bmatrix}
a & 0 & 0 \\
0 & b & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
a & 0 & 0 \\
0 & b & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = ax_1
$$

$$
y_2 = by_1
$$

---

## Ejemplo completo en 2D: rotación + traslación

Queremos aplicar a un punto:

$$
p =
\begin{bmatrix}
4 \\
1
\end{bmatrix}
$$

una rotación de:

$$
\alpha = -90^\circ
$$

y luego una traslación:

$$
t =
\begin{bmatrix}
3 \\
2
\end{bmatrix}
$$

Para $\alpha=-90^\circ$:

$$
R(-90^\circ) =
\begin{bmatrix}
0 & -1 \\
1 & 0
\end{bmatrix}
$$

La transformación no homogénea sería:

$$
p_2 = Rp + t
$$

Calculamos:

$$
Rp =
\begin{bmatrix}
0 & -1 \\
1 & 0
\end{bmatrix}
\begin{bmatrix}
4 \\
1
\end{bmatrix}
=
\begin{bmatrix}
-1 \\
4
\end{bmatrix}
$$

Sumamos la traslación:

$$
p_2 =
\begin{bmatrix}
-1 \\
4
\end{bmatrix}
+
\begin{bmatrix}
3 \\
2
\end{bmatrix}
=
\begin{bmatrix}
2 \\
6
\end{bmatrix}
$$

Ahora lo hacemos con una única matriz homogénea:

$$
H =
\begin{bmatrix}
0 & -1 & 3 \\
1 & 0 & 2 \\
0 & 0 & 1
\end{bmatrix}
$$

El punto en homogéneas es:

$$
\tilde{p} =
\begin{bmatrix}
4 \\
1 \\
1
\end{bmatrix}
$$

Multiplicamos:

$$
\tilde{p}_2 =
H\tilde{p}
$$

$$
\tilde{p}_2 =
\begin{bmatrix}
0 & -1 & 3 \\
1 & 0 & 2 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
4 \\
1 \\
1
\end{bmatrix}
$$

Calculamos:

$$
x_2 = 0 \cdot 4 + (-1) \cdot 1 + 3 \cdot 1 = 2
$$

$$
y_2 = 1 \cdot 4 + 0 \cdot 1 + 2 \cdot 1 = 6
$$

$$
w_2 = 1
$$

Por tanto:

$$
\tilde{p}_2 =
\begin{bmatrix}
2 \\
6 \\
1
\end{bmatrix}
$$

y el punto cartesiano final es:

$$
p_2 =
\begin{bmatrix}
2 \\
6
\end{bmatrix}
$$

---

# 5.6 Matrices homogéneas en 3D

En 3D, las coordenadas homogéneas tienen cuatro componentes:

$$
\tilde{P} =
\begin{bmatrix}
X \\
Y \\
Z \\
1
\end{bmatrix}
$$

Una transformación homogénea 3D tiene tamaño:

$$
4 \times 4
$$

La forma habitual es:

$$
T =
\begin{bmatrix}
R & t \\
0 & 1
\end{bmatrix}
$$

donde:

$$
R =
\begin{bmatrix}
r_{11} & r_{12} & r_{13} \\
r_{21} & r_{22} & r_{23} \\
r_{31} & r_{32} & r_{33}
\end{bmatrix}
$$

es una matriz $3 \times 3$, y:

$$
t =
\begin{bmatrix}
t_x \\
t_y \\
t_z
\end{bmatrix}
$$

es el vector de traslación.

Escrita completa:

$$
T =
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & t_x \\
r_{21} & r_{22} & r_{23} & t_y \\
r_{31} & r_{32} & r_{33} & t_z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
X_2 \\
Y_2 \\
Z_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & t_x \\
r_{21} & r_{22} & r_{23} & t_y \\
r_{31} & r_{32} & r_{33} & t_z \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
X_2 = r_{11}X_1 + r_{12}Y_1 + r_{13}Z_1 + t_x
$$

$$
Y_2 = r_{21}X_1 + r_{22}Y_1 + r_{23}Z_1 + t_y
$$

$$
Z_2 = r_{31}X_1 + r_{32}Y_1 + r_{33}Z_1 + t_z
$$

$$
1 = 1
$$

Por tanto, en forma compacta:

$$
P_2 = RP_1 + t
$$

pero escrito como una única multiplicación homogénea:

$$
\tilde{P}_2 = T\tilde{P}_1
$$

---

## Traslación homogénea 3D

$$
T =
\begin{bmatrix}
1 & 0 & 0 & \Delta X \\
0 & 1 & 0 & \Delta Y \\
0 & 0 & 1 & \Delta Z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

---

## Escalado homogéneo 3D

$$
S =
\begin{bmatrix}
a & 0 & 0 & 0 \\
0 & b & 0 & 0 \\
0 & 0 & c & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

---

## Rotación homogénea 3D alrededor del eje Z

$$
R_z(\alpha) =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & 0 & 0 \\
-\sin(\alpha) & \cos(\alpha) & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

---

## Ejemplo completo en 3D: rotación + traslación

Sea:

$$
P =
\begin{bmatrix}
1 \\
2 \\
3
\end{bmatrix}
$$

Queremos aplicar una rotación de $90^\circ$ alrededor del eje $Z$ y luego una traslación:

$$
t =
\begin{bmatrix}
4 \\
0 \\
-1
\end{bmatrix}
$$

La rotación es:

$$
R_z(90^\circ) =
\begin{bmatrix}
0 & 1 & 0 \\
-1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

La matriz homogénea completa es:

$$
T =
\begin{bmatrix}
0 & 1 & 0 & 4 \\
-1 & 0 & 0 & 0 \\
0 & 0 & 1 & -1 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

El punto homogéneo es:

$$
\tilde{P} =
\begin{bmatrix}
1 \\
2 \\
3 \\
1
\end{bmatrix}
$$

Multiplicamos:

$$
\tilde{P}_2 =
T\tilde{P}
$$

$$
\tilde{P}_2 =
\begin{bmatrix}
0 & 1 & 0 & 4 \\
-1 & 0 & 0 & 0 \\
0 & 0 & 1 & -1 \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 \\
2 \\
3 \\
1
\end{bmatrix}
$$

Calculamos:

$$
X_2 = 0 \cdot 1 + 1 \cdot 2 + 0 \cdot 3 + 4 \cdot 1 = 6
$$

$$
Y_2 = -1 \cdot 1 + 0 \cdot 2 + 0 \cdot 3 + 0 \cdot 1 = -1
$$

$$
Z_2 = 0 \cdot 1 + 0 \cdot 2 + 1 \cdot 3 + (-1) \cdot 1 = 2
$$

$$
w_2 = 1
$$

Por tanto:

$$
\tilde{P}_2 =
\begin{bmatrix}
6 \\
-1 \\
2 \\
1
\end{bmatrix}
$$

y en coordenadas cartesianas:

$$
P_2 =
\begin{bmatrix}
6 \\
-1 \\
2
\end{bmatrix}
$$

---

# 5.7 Concatenación de transformaciones homogéneas

La gran ventaja de las matrices homogéneas es que se pueden concatenar fácilmente.

Si tenemos dos transformaciones:

$$
\tilde{p}_2 = H_1\tilde{p}_1
$$

y:

$$
\tilde{p}_3 = H_2\tilde{p}_2
$$

entonces:

$$
\tilde{p}_3 = H_2(H_1\tilde{p}_1)
$$

Por asociatividad de la multiplicación matricial:

$$
\tilde{p}_3 = (H_2H_1)\tilde{p}_1
$$

Por tanto, la transformación total es:

$$
H_{total} = H_2H_1
$$

Esto permite juntar varias operaciones en una sola matriz:

$$
H_{total} = H_n \cdots H_3H_2H_1
$$

El orden importa.

En general:

$$
H_2H_1 \neq H_1H_2
$$

Por tanto, rotar y luego trasladar no suele dar el mismo resultado que trasladar y luego rotar.

---

## Ejemplo: trasladar y luego escalar

Sea:

$$
p =
\begin{bmatrix}
1 \\
2 \\
1
\end{bmatrix}
$$

Traslación:

$$
T =
\begin{bmatrix}
1 & 0 & 3 \\
0 & 1 & 1 \\
0 & 0 & 1
\end{bmatrix}
$$

Escalado:

$$
S =
\begin{bmatrix}
2 & 0 & 0 \\
0 & 2 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Si primero trasladamos y luego escalamos:

$$
p_2 = S T p
$$

Primero calculamos la matriz total:

$$
H = ST
$$

$$
H =
\begin{bmatrix}
2 & 0 & 0 \\
0 & 2 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 3 \\
0 & 1 & 1 \\
0 & 0 & 1
\end{bmatrix}
=
\begin{bmatrix}
2 & 0 & 6 \\
0 & 2 & 2 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicamos:

$$
p_2 =
\begin{bmatrix}
2 & 0 & 6 \\
0 & 2 & 2 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 \\
2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
8 \\
6 \\
1
\end{bmatrix}
$$

El punto final es:

$$
(8,6)
$$

---

# 6. Afinidades y homografías

Una vez tenemos matrices homogéneas, podemos modificar más parámetros de forma arbitraria.

En 2D, una matriz homogénea general tiene esta forma:

$$
H =
\begin{bmatrix}
h_{11} & h_{12} & h_{13} \\
h_{21} & h_{22} & h_{23} \\
h_{31} & h_{32} & h_{33}
\end{bmatrix}
$$

Dependiendo de qué parámetros permitamos cambiar, obtenemos distintos tipos de transformaciones.

Aunque aquí lo explicamos en 2D, la idea se puede extrapolar a 3D usando matrices $4 \times 4$.

---

# 6.1 Transformación euclídea o rígida

Una transformación euclídea conserva:

- distancias,
- ángulos,
- forma,
- tamaño.

Solo permite:

- rotación,
- traslación.

Su matriz homogénea 2D es:

$$
H =
\begin{bmatrix}
\cos(\alpha) & \sin(\alpha) & t_x \\
-\sin(\alpha) & \cos(\alpha) & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Tiene la forma:

$$
p_2 = Rp_1 + t
$$

---

## Ejemplo

Sea:

$$
\alpha = -90^\circ
$$

y:

$$
t =
\begin{bmatrix}
3 \\
2
\end{bmatrix}
$$

La matriz es:

$$
H =
\begin{bmatrix}
0 & -1 & 3 \\
1 & 0 & 2 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicada al punto:

$$
p =
\begin{bmatrix}
4 \\
1 \\
1
\end{bmatrix}
$$

da:

$$
Hp =
\begin{bmatrix}
2 \\
6 \\
1
\end{bmatrix}
$$

La figura se mueve y rota, pero no cambia de tamaño ni se deforma.

---

# 6.2 Transformación de similitud

Una transformación de similitud permite:

- rotación,
- traslación,
- escalado uniforme.

Conserva la forma y los ángulos, pero no necesariamente el tamaño.

La matriz es:

$$
H =
\begin{bmatrix}
s\cos(\alpha) & s\sin(\alpha) & t_x \\
-s\sin(\alpha) & s\cos(\alpha) & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

donde $s$ es el factor de escala.

---

## Ejemplo

Sea:

$$
s = 2
$$

$$
\alpha = 90^\circ
$$

$$
t =
\begin{bmatrix}
1 \\
3
\end{bmatrix}
$$

Como:

$$
\cos(90^\circ)=0
$$

$$
\sin(90^\circ)=1
$$

tenemos:

$$
H =
\begin{bmatrix}
0 & 2 & 1 \\
-2 & 0 & 3 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicamos a:

$$
p =
\begin{bmatrix}
2 \\
1 \\
1
\end{bmatrix}
$$

$$
Hp =
\begin{bmatrix}
0 & 2 & 1 \\
-2 & 0 & 3 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
2 \\
1 \\
1
\end{bmatrix}
=
\begin{bmatrix}
3 \\
-1 \\
1
\end{bmatrix}
$$

El punto final es:

$$
(3,-1)
$$

---

# 6.3 Transformación afín

Una transformación afín permite liberar los cuatro parámetros de la matriz $2 \times 2$ superior izquierda.

Su forma es:

$$
H =
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Equivale a:

$$
p_2 = Ap_1 + t
$$

donde:

$$
A =
\begin{bmatrix}
a & b \\
c & d
\end{bmatrix}
$$

y:

$$
t =
\begin{bmatrix}
t_x \\
t_y
\end{bmatrix}
$$

Una transformación afín puede representar:

- rotación,
- traslación,
- escalado no uniforme,
- cizalla,
- deformación lineal.

Las transformaciones afines conservan:

- rectas,
- paralelismo entre rectas.

Pero no necesariamente conservan:

- ángulos,
- distancias,
- áreas.

---

## Cizalla horizontal

Una cizalla horizontal tiene la forma:

$$
H =
\begin{bmatrix}
1 & k & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicando:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
1 & k & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

obtenemos:

$$
x_2 = x_1 + ky_1
$$

$$
y_2 = y_1
$$

---

## Ejemplo de cizalla

Sea:

$$
k = 2
$$

y:

$$
p =
\begin{bmatrix}
1 \\
3 \\
1
\end{bmatrix}
$$

Entonces:

$$
H =
\begin{bmatrix}
1 & 2 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Aplicamos:

$$
Hp =
\begin{bmatrix}
1 & 2 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 \\
3 \\
1
\end{bmatrix}
=
\begin{bmatrix}
7 \\
3 \\
1
\end{bmatrix}
$$

El punto $(1,3)$ pasa a $(7,3)$.

---

## Ejemplo de transformación afín general

Sea:

$$
H =
\begin{bmatrix}
2 & 1 & 3 \\
0.5 & 1 & -2 \\
0 & 0 & 1
\end{bmatrix}
$$

y:

$$
p =
\begin{bmatrix}
2 \\
4 \\
1
\end{bmatrix}
$$

Aplicamos:

$$
Hp =
\begin{bmatrix}
2 & 1 & 3 \\
0.5 & 1 & -2 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
2 \\
4 \\
1
\end{bmatrix}
$$

Calculamos:

$$
x_2 = 2 \cdot 2 + 1 \cdot 4 + 3 \cdot 1 = 11
$$

$$
y_2 = 0.5 \cdot 2 + 1 \cdot 4 - 2 \cdot 1 = 3
$$

$$
w_2 = 1
$$

Por tanto:

$$
Hp =
\begin{bmatrix}
11 \\
3 \\
1
\end{bmatrix}
$$

El punto final es:

$$
(11,3)
$$

---

# 6.4 Homografía

Una homografía es una transformación proyectiva 2D más general que una afinidad.

Tiene la forma:

$$
H =
\begin{bmatrix}
h_{11} & h_{12} & h_{13} \\
h_{21} & h_{22} & h_{23} \\
h_{31} & h_{32} & h_{33}
\end{bmatrix}
$$

Aplicada a un punto homogéneo:

$$
\tilde{p}_1 =
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

da:

$$
\tilde{p}_2 =
H\tilde{p}_1
$$

Es decir:

$$
\begin{bmatrix}
x'_2 \\
y'_2 \\
w'_2
\end{bmatrix}
=
\begin{bmatrix}
h_{11} & h_{12} & h_{13} \\
h_{21} & h_{22} & h_{23} \\
h_{31} & h_{32} & h_{33}
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

Al multiplicar:

$$
x'_2 = h_{11}x_1 + h_{12}y_1 + h_{13}
$$

$$
y'_2 = h_{21}x_1 + h_{22}y_1 + h_{23}
$$

$$
w'_2 = h_{31}x_1 + h_{32}y_1 + h_{33}
$$

Para volver a coordenadas cartesianas:

$$
x_2 = \frac{x'_2}{w'_2}
$$

$$
y_2 = \frac{y'_2}{w'_2}
$$

Por tanto:

$$
x_2 =
\frac{
h_{11}x_1 + h_{12}y_1 + h_{13}
}{
h_{31}x_1 + h_{32}y_1 + h_{33}
}
$$

$$
y_2 =
\frac{
h_{21}x_1 + h_{22}y_1 + h_{23}
}{
h_{31}x_1 + h_{32}y_1 + h_{33}
}
$$

Aquí aparece una diferencia importante respecto a la afinidad:

- En una afinidad, la última fila es:

$$
\begin{bmatrix}
0 & 0 & 1
\end{bmatrix}
$$

y por tanto:

$$
w'_2 = 1
$$

- En una homografía general, la última fila puede ser:

$$
\begin{bmatrix}
h_{31} & h_{32} & h_{33}
\end{bmatrix}
$$

y entonces $w'_2$ depende del punto.

Eso provoca efectos proyectivos, como perspectiva.

---

## Grados de libertad de una homografía

Una matriz $3 \times 3$ tiene 9 elementos.

Pero en coordenadas homogéneas una matriz está definida salvo escala.

Es decir:

$$
H
$$

y:

$$
\lambda H
$$

representan la misma homografía si:

$$
\lambda \neq 0
$$

Por tanto, una homografía 2D tiene:

$$
9 - 1 = 8
$$

grados de libertad.

---

## Propiedades geométricas de una homografía

Una homografía conserva:

- rectas,
- incidencia entre rectas,
- intersecciones.

Es decir, una recta sigue siendo una recta después de aplicar una homografía.

Pero no necesariamente conserva:

- paralelismo,
- distancias,
- ángulos,
- áreas.

Por eso una homografía puede modelar efectos de perspectiva.

---

## Ejemplo numérico de homografía

Sea:

$$
H =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0.1 & 0 & 1
\end{bmatrix}
$$

y el punto:

$$
p =
\begin{bmatrix}
10 \\
5 \\
1
\end{bmatrix}
$$

Aplicamos:

$$
Hp =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0.1 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
10 \\
5 \\
1
\end{bmatrix}
$$

Calculamos:

$$
x' = 1 \cdot 10 + 0 \cdot 5 + 0 \cdot 1 = 10
$$

$$
y' = 0 \cdot 10 + 1 \cdot 5 + 0 \cdot 1 = 5
$$

$$
w' = 0.1 \cdot 10 + 0 \cdot 5 + 1 \cdot 1 = 2
$$

Entonces:

$$
\tilde{p}_2 =
\begin{bmatrix}
10 \\
5 \\
2
\end{bmatrix}
$$

Para volver a coordenadas cartesianas dividimos entre $w'$:

$$
x_2 = \frac{10}{2} = 5
$$

$$
y_2 = \frac{5}{2} = 2.5
$$

Por tanto:

$$
p_2 =
\begin{bmatrix}
5 \\
2.5
\end{bmatrix}
$$

La división por $w'$ produce el efecto proyectivo.

---

## Comparación entre afinidad y homografía

Una transformación afín 2D tiene esta forma:

$$
H_{afin} =
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Una homografía general tiene esta forma:

$$
H_{hom} =
\begin{bmatrix}
h_{11} & h_{12} & h_{13} \\
h_{21} & h_{22} & h_{23} \\
h_{31} & h_{32} & h_{33}
\end{bmatrix}
$$

La diferencia clave está en la última fila.

En una afinidad:

$$
w' = 1
$$

En una homografía:

$$
w' = h_{31}x + h_{32}y + h_{33}
$$

Por eso la homografía puede representar perspectiva.

---

**Insertar imagen del PDF, página 34: explicación visual de homografía 2D como transformación lineal general entre planos, conservando rectas e incidencias.**

**Insertar imagen del PDF, página 43: relación entre homografías plano-imagen e imagen-imagen.**

---

## Extrapolación a 3D

En 3D ocurre algo parecido.

Una transformación afín 3D tiene la forma:

$$
H =
\begin{bmatrix}
a_{11} & a_{12} & a_{13} & t_x \\
a_{21} & a_{22} & a_{23} & t_y \\
a_{31} & a_{32} & a_{33} & t_z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

donde la submatriz:

$$
A =
\begin{bmatrix}
a_{11} & a_{12} & a_{13} \\
a_{21} & a_{22} & a_{23} \\
a_{31} & a_{32} & a_{33}
\end{bmatrix}
$$

puede representar rotaciones, escalados, cizallas y deformaciones lineales en 3D.

Una transformación proyectiva 3D más general tendría una última fila no necesariamente igual a:

$$
\begin{bmatrix}
0 & 0 & 0 & 1
\end{bmatrix}
$$

Por tanto, igual que en 2D, aparecería una división final por la última coordenada homogénea.

---

# 7. Resumen final

Las transformaciones geométricas pueden entenderse como operaciones sobre puntos.

En coordenadas normales:

- rotación y escalado se pueden escribir como:

$$
p_2 = Ap_1
$$

- traslación necesita:

$$
p_2 = p_1 + t
$$

- rotación + traslación necesita:

$$
p_2 = Rp_1 + t
$$

El problema es que esto no es una única multiplicación matricial en las coordenadas originales.

Para solucionarlo se usan coordenadas homogéneas:

En 2D:

$$
\begin{bmatrix}
x \\
y
\end{bmatrix}
\rightarrow
\begin{bmatrix}
x \\
y \\
1
\end{bmatrix}
$$

En 3D:

$$
\begin{bmatrix}
X \\
Y \\
Z
\end{bmatrix}
\rightarrow
\begin{bmatrix}
X \\
Y \\
Z \\
1
\end{bmatrix}
$$

Gracias a esta dimensión extra, una transformación afín puede escribirse como una única matriz:

En 2D:

$$
\begin{bmatrix}
x_2 \\
y_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
a & b & t_x \\
c & d & t_y \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
x_1 \\
y_1 \\
1
\end{bmatrix}
$$

En 3D:

$$
\begin{bmatrix}
X_2 \\
Y_2 \\
Z_2 \\
1
\end{bmatrix}
=
\begin{bmatrix}
R & t \\
0 & 1
\end{bmatrix}
\begin{bmatrix}
X_1 \\
Y_1 \\
Z_1 \\
1
\end{bmatrix}
$$

Así podemos concatenar transformaciones mediante productos de matrices:

$$
H_{total} = H_n \cdots H_3H_2H_1
$$

Finalmente, al liberar más parámetros de la matriz homogénea aparecen transformaciones más generales:

| Tipo de transformación | Forma aproximada | Conserva |
|---|---|---|
| Euclídea | Rotación + traslación | Distancias y ángulos |
| Similitud | Rotación + traslación + escala uniforme | Ángulos y forma |
| Afín | Matriz $2 \times 2$ general + traslación | Rectas y paralelismo |
| Homografía | Matriz $3 \times 3$ general | Rectas e incidencias |

La idea clave es:

> Las coordenadas homogéneas permiten convertir transformaciones con suma externa, como la traslación, en multiplicaciones matriciales. Esto permite representar y concatenar transformaciones geométricas de forma compacta y elegante.