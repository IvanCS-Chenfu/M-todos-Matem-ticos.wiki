<a id="grafos-4"></a>

# Grafos (4)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **5.7** y reúne el resto del temario hasta el apartado **8.4**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

---

<a id="indice-grafos-4"></a>

## 📑 Índice de esta cuarta página

5. **Continuación de matemáticas para optimización en grafos**
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)
   - [6.3. Loop closure o cierre de bucle](#6-3-loop-closure-o-cierre-de-bucle)
   - [6.4. Landmarks en SLAM](#6-4-landmarks-en-slam)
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

<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

En un problema de optimización de grafos, cada restricción depende únicamente de un pequeño subconjunto de las variables.

Por ejemplo, una arista de odometría entre dos poses:

$$
x_i
\longleftrightarrow
x_j
$$

produce un residuo:

$$
e_{ij}(x_i,x_j)
$$

que depende de \(x_i\) y \(x_j\), pero no depende directamente de todas las demás poses del mapa.

Por ello, al calcular el jacobiano global:

$$
J
=
\frac{\partial e}{\partial x}
$$

la mayoría de sus bloques son cero.

```text
restricción local
→ pocas variables implicadas
→ pocos bloques no nulos
→ matriz dispersa
→ menor memoria
→ resolución más eficiente
```

Esta propiedad es una de las razones por las que los métodos de optimización de grafos pueden trabajar con trayectorias formadas por miles o millones de variables.

El patrón de ceros no es accidental. Refleja directamente la estructura del grafo.

```mermaid
flowchart LR
    G["Grafo de factores"]
    R["Dependencias locales"]
    J["Jacobiano disperso J"]
    H["Hessiana aproximada H = JᵀΩJ"]
    S["Sistema lineal disperso"]
    O["Actualización de las variables"]

    G --> R
    R --> J
    J --> H
    H --> S
    S --> O

    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa"
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

---

### 5.7.1. Idea central

En SLAM no todas las mediciones dependen de todas las variables.

Una medición de odometría entre \(x_i\) y \(x_j\) solo conecta esas dos poses.

Una observación de un landmark conecta:

```text
una pose
+
un landmark
```

Un prior suele afectar a una sola variable.

Por tanto, cada residuo aporta información únicamente a unos pocos bloques del sistema.

---

### 5.7.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir qué es un jacobiano;
2. interpretar una fila de un jacobiano;
3. interpretar una columna de un jacobiano;
4. distinguir derivadas escalares y jacobianos;
5. reconocer dependencias locales;
6. identificar qué variables afectan a un residuo;
7. entender los jacobianos por bloques;
8. construir conceptualmente un jacobiano global;
9. reconocer bloques estructuralmente nulos;
10. distinguir una matriz densa de una matriz dispersa;
11. interpretar un patrón de dispersión;
12. relacionar el patrón de \(J\) con el grafo;
13. comprender por qué un prior produce un bloque local;
14. comprender por qué una arista binaria produce dos bloques;
15. interpretar la estructura de una cadena de odometría;
16. interpretar el efecto de un cierre de ciclo;
17. construir la Hessiana aproximada;
18. comprender \(H=J^T\Omega J\);
19. interpretar los bloques diagonales de \(H\);
20. interpretar los bloques fuera de la diagonal;
21. entender por qué \(H\) es simétrica;
22. interpretar el vector \(g=J^T\Omega e\);
23. reconocer un sistema normal disperso;
24. comprender el ahorro de memoria;
25. comprender el ahorro computacional;
26. reconocer el fenómeno de *fill-in*;
27. entender la importancia del orden de variables;
28. interpretar la eliminación de variables;
29. comprender la factorización de Cholesky dispersa;
30. interpretar el complemento de Schur;
31. distinguir estructura pose-pose y pose-landmark;
32. comprender el papel de los bloques;
33. reconocer formatos de almacenamiento disperso;
34. distinguir COO, CSR y CSC;
35. comprender el cálculo de jacobianos analíticos;
36. comprender el cálculo de jacobianos numéricos;
37. comprender la diferenciación automática;
38. reconocer errores por dimensiones incorrectas;
39. reconocer errores por orden inconsistente;
40. reconocer ceros numéricos y ceros estructurales;
41. conectar la dispersión con Gauss-Newton;
42. conectar la dispersión con Levenberg-Marquardt;
43. conectar la dispersión con Graph SLAM;
44. conectar la dispersión con Bundle Adjustment;
45. interpretar la escalabilidad;
46. comprender la optimización incremental;
47. reconocer la relación con GTSAM;
48. reconocer la relación con g2o;
49. reconocer la relación con Ceres;
50. interpretar una figura conjunta de grafo y matriz dispersa.

---

### 5.7.3. De un residuo a su jacobiano

Sea un residuo vectorial:

$$
e_k(x)
\in
\mathbb{R}^{m_k}
$$

y un vector global de variables:

$$
x
\in
\mathbb{R}^{n}
$$

Su jacobiano es:

$$
J_k
=
\frac{\partial e_k}{\partial x}
\in
\mathbb{R}^{m_k\times n}
$$

Cada fila indica cómo cambia una componente del residuo.

Cada columna indica cómo cambia el residuo al modificar una componente de las variables.

---

### 5.7.4. Interpretación de una derivada parcial

El elemento:

$$
[J_k]_{pq}
=
\frac{\partial e_{k,p}}
{\partial x_q}
$$

mide la sensibilidad de la componente \(p\) del residuo respecto a la componente \(q\) del estado.

```text
valor grande:
pequeños cambios en la variable
alteran mucho el residuo

valor cercano a cero:
la influencia local es pequeña

cero estructural:
el residuo no depende de esa variable
```

---

### 5.7.5. Dependencia local

Supongamos un vector global de poses:

$$
X=
\begin{bmatrix}
x_0\\
x_1\\
x_2\\
x_3
\end{bmatrix}
$$

y una restricción:

$$
e_{12}=e_{12}(x_1,x_2)
$$

Entonces:

$$
\frac{\partial e_{12}}
{\partial x_0}
=
0
$$

y:

$$
\frac{\partial e_{12}}
{\partial x_3}
=
0
$$

Solo aparecen dos bloques no nulos:

$$
\frac{\partial e_{12}}
{\partial x_1}
$$

y:

$$
\frac{\partial e_{12}}
{\partial x_2}
$$

---

### 5.7.6. Residuo de una arista de pose

En un pose graph:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo puede escribirse como:

$$
e_{ij}
=
\operatorname{Log}
\left(
z_{ij}^{-1}
\oplus
\hat z_{ij}
\right)
$$

Este residuo depende de:

```text
pose de origen xi
pose de destino xj
medición zij
```

La medición es un dato fijo. Las variables optimizadas son \(x_i\) y \(x_j\).

---

### 5.7.7. Jacobianos locales de una arista

Se definen:

$$
A_{ij}
=
\frac{\partial e_{ij}}
{\partial x_i}
$$

$$
B_{ij}
=
\frac{\partial e_{ij}}
{\partial x_j}
$$

Si las poses pertenecen a \(SE(2)\), el residuo tiene normalmente tres componentes y cada pose tiene tres grados de libertad.

Por tanto:

$$
A_{ij},B_{ij}
\in
\mathbb{R}^{3\times3}
$$

---

### 5.7.8. Fila de bloques del jacobiano

Para la arista \((1,2)\), la fila de bloques es:

$$
J_{12}
=
\begin{bmatrix}
0
&
A_{12}
&
B_{12}
&
0
\end{bmatrix}
$$

Cada símbolo representa un bloque \(3\times3\).

La estructura indica:

```text
x0:
no participa

x1:
participa mediante A12

x2:
participa mediante B12

x3:
no participa
```

---

### 5.7.9. Jacobiano de un prior

Un prior sobre \(x_0\) tiene un residuo:

$$
e_0=e_0(x_0)
$$

Su fila de bloques es:

$$
J_0
=
\begin{bmatrix}
P_0
&
0
&
0
&
0
\end{bmatrix}
$$

donde:

$$
P_0
=
\frac{\partial e_0}
{\partial x_0}
$$

Un factor unario produce un único bloque no nulo.

---

### 5.7.10. Jacobiano de una cadena de poses

Consideremos:

```text
prior ─ x0 ─ x1 ─ x2 ─ x3
```

con restricciones:

```text
prior sobre x0
z01
z12
z23
```

El jacobiano por bloques tiene el patrón:

$$
J=
\begin{bmatrix}
P_0 & 0 & 0 & 0\\
A_{01} & B_{01} & 0 & 0\\
0 & A_{12} & B_{12} & 0\\
0 & 0 & A_{23} & B_{23}
\end{bmatrix}
$$

Los bloques alejados de la diagonal son cero.

---

### 5.7.11. Apilado de residuos

Todos los residuos se apilan:

$$
e(X)
=
\begin{bmatrix}
e_0\\
e_{01}\\
e_{12}\\
e_{23}
\end{bmatrix}
$$

El jacobiano global se obtiene apilando sus jacobianos locales:

$$
J=
\begin{bmatrix}
J_0\\
J_{01}\\
J_{12}\\
J_{23}
\end{bmatrix}
$$

El orden de las filas debe coincidir con el orden de los residuos.

---

### 5.7.12. Dimensiones del jacobiano global

Si existen:

- \(n\) poses 2D;
- tres componentes por pose;
- \(m\) restricciones de pose;
- tres componentes por residuo;

entonces:

$$
X\in\mathbb{R}^{3n}
$$

$$
e\in\mathbb{R}^{3m}
$$

y:

$$
J\in\mathbb{R}^{3m\times3n}
$$

A pesar de su tamaño, cada fila de bloques contiene muy pocos bloques no nulos.

---

### 5.7.13. Matriz densa

Una matriz densa almacena todos sus elementos:

$$
M=
\begin{bmatrix}
m_{11}&m_{12}&\cdots&m_{1n}\\
m_{21}&m_{22}&\cdots&m_{2n}\\
\vdots&\vdots&\ddots&\vdots\\
m_{n1}&m_{n2}&\cdots&m_{nn}
\end{bmatrix}
$$

Aunque muchos valores sean cero, una representación densa reserva memoria para todos ellos.

Para una matriz \(N\times N\), el almacenamiento crece aproximadamente como:

$$
O(N^2)
$$

---

### 5.7.14. Matriz dispersa

Una matriz dispersa contiene muchos ceros y almacena principalmente:

- valores no nulos;
- índices de fila;
- índices de columna;
- punteros de estructura.

Ejemplo:

$$
M=
\begin{bmatrix}
5&0&0&2\\
0&7&0&0\\
0&0&3&0\\
2&0&0&6
\end{bmatrix}
$$

Solo seis de sus dieciséis elementos son no nulos.

---

### 5.7.15. Densidad y dispersión

La densidad puede definirse como:

$$
\operatorname{densidad}(M)
=
\frac{\operatorname{nnz}(M)}
{\operatorname{filas}(M)\operatorname{columnas}(M)}
$$

donde:

$$
\operatorname{nnz}(M)
$$

es el número de elementos no nulos.

La dispersión puede expresarse como:

$$
\operatorname{dispersión}(M)
=
1-\operatorname{densidad}(M)
$$

---

### 5.7.16. Ceros estructurales

Un cero estructural aparece porque una función no depende de una variable.

Por ejemplo:

$$
e_{12}(x_1,x_2)
$$

no depende de \(x_5\).

Por tanto:

$$
\frac{\partial e_{12}}
{\partial x_5}
=
0
$$

independientemente del valor de las poses.

Ese cero está determinado por la topología del grafo.

---

### 5.7.17. Ceros numéricos

Un bloque que normalmente podría ser no nulo puede tomar accidentalmente valor cero en una configuración concreta.

Ejemplo:

$$
\frac{\partial e}{\partial x}
=
\cos(x)
$$

Para:

$$
x=\frac{\pi}{2}
$$

la derivada vale cero.

Sin embargo, la función sí depende de \(x\).

Este es un cero numérico, no estructural.

---

### 5.7.18. Patrón de dispersión

El patrón de dispersión indica qué posiciones pueden contener valores no nulos.

Puede representarse mediante:

```text
■ bloque no nulo
· bloque nulo
```

Para una cadena:

```text
       x0  x1  x2  x3

prior  ■   ·   ·   ·
z01    ■   ■   ·   ·
z12    ·   ■   ■   ·
z23    ·   ·   ■   ■
```

El valor exacto de cada bloque cambia durante la optimización, pero el patrón suele mantenerse.

---

### 5.7.19. El grafo determina el patrón

Cada factor indica qué variables participan en un residuo.

Por tanto:

```text
nodo variable
→ grupo de columnas

factor
→ grupo de filas

conexión factor-variable
→ bloque potencialmente no nulo
```

La matriz dispersa es otra forma de representar la conectividad del factor graph.

---

### 5.7.20. Efecto de un cierre de ciclo

Supongamos una cadena:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4
```

El jacobiano tiene bloques próximos a la diagonal.

Si se añade:

```text
x0 ───────────── x4
```

aparece una nueva fila con bloques en columnas alejadas:

```text
       x0  x1  x2  x3  x4

z40    ■   ·   ·   ·   ■
```

El cierre de ciclo añade una conexión de largo alcance.

---

### 5.7.21. Restricciones pose-landmark

Una observación puede depender de:

$$
e_{ik}=e_{ik}(x_i,l_k)
$$

donde:

- \(x_i\) es una pose;
- \(l_k\) es un landmark.

Su fila de bloques contiene:

```text
un bloque en las columnas de xi

un bloque en las columnas de lk
```

No depende directamente de las demás poses ni de los demás landmarks.

---

### 5.7.22. Estructura bipartita en SLAM con landmarks

Si el vector de estado se ordena como:

$$
X=
\begin{bmatrix}
x_0\\
x_1\\
\vdots\\
l_0\\
l_1\\
\vdots
\end{bmatrix}
$$

la Hessiana puede escribirse por bloques:

$$
H=
\begin{bmatrix}
H_{xx}&H_{xl}\\
H_{lx}&H_{ll}
\end{bmatrix}
$$

Esta estructura permite eliminar landmarks mediante el complemento de Schur.

---

### 5.7.23. Del jacobiano a la Hessiana aproximada

En Gauss-Newton:

$$
H
=
J^T\Omega J
$$

y:

$$
g
=
J^T\Omega e
$$

El sistema lineal es:

$$
H\Delta X=-g
$$

Si \(J\) es disperso y \(\Omega\) es bloque diagonal, \(H\) también suele ser dispersa.

---

### 5.7.24. Contribución de una arista a \(H\)

Para una restricción entre \(x_i\) y \(x_j\):

$$
J_{ij}
=
\begin{bmatrix}
A_{ij}&B_{ij}
\end{bmatrix}
$$

Su contribución local es:

$$
J_{ij}^T
\Omega_{ij}
J_{ij}
=
\begin{bmatrix}
A_{ij}^T\Omega_{ij}A_{ij}
&
A_{ij}^T\Omega_{ij}B_{ij}\\
B_{ij}^T\Omega_{ij}A_{ij}
&
B_{ij}^T\Omega_{ij}B_{ij}
\end{bmatrix}
$$

Estos cuatro bloques se insertan en las posiciones correspondientes a \(x_i\) y \(x_j\).

---

### 5.7.25. Bloques diagonales de \(H\)

El bloque:

$$
H_{ii}
$$

acumula información de todas las restricciones que afectan a \(x_i\).

Si una pose está conectada con muchas mediciones, su bloque diagonal recibe varias contribuciones.

Conceptualmente:

$$
H_{ii}
=
\sum_{k\in\mathcal{N}(i)}
J_{k,i}^T
\Omega_k
J_{k,i}
$$

---

### 5.7.26. Bloques fuera de la diagonal

El bloque:

$$
H_{ij}
$$

aparece cuando alguna restricción depende simultáneamente de \(x_i\) y \(x_j\).

Por tanto:

```text
arista entre xi y xj
→ bloque Hij potencialmente no nulo
```

Si no existe una relación directa, el bloque puede ser estructuralmente nulo antes de la factorización.

---

### 5.7.27. Simetría de la Hessiana

Como:

$$
H=J^T\Omega J
$$

y \(\Omega\) es simétrica:

$$
H^T=H
$$

Por bloques:

$$
H_{ji}=H_{ij}^T
$$

Solo es necesario almacenar una de las dos mitades cuando el formato y el algoritmo lo permiten.

---

### 5.7.28. Vector del gradiente

El vector:

$$
g=J^T\Omega e
$$

tiene un bloque por variable.

Cada factor añade contribuciones únicamente a las variables que conecta.

Para una arista \((i,j)\):

$$
g_i
\mathrel{+}=
A_{ij}^T\Omega_{ij}e_{ij}
$$

$$
g_j
\mathrel{+}=
B_{ij}^T\Omega_{ij}e_{ij}
$$

---

### 5.7.29. Ensamblaje local

No es necesario construir primero una matriz densa completa.

Cada factor puede calcular localmente:

```text
residuo
jacobianos
información
bloques de H
bloques de g
```

y acumularlos en el sistema global.

Esta operación se conoce como ensamblaje.

---

### 5.7.30. Sistema normal disperso

La actualización se obtiene resolviendo:

$$
H\Delta X=-g
$$

No se recomienda calcular:

$$
\Delta X=-H^{-1}g
$$

mediante una inversa explícita.

Se utilizan factorizaciones o solucionadores iterativos que aprovechan la dispersión.

---

### 5.7.31. Factorización de Cholesky

Si \(H\) es simétrica definida positiva, puede factorizarse como:

$$
H=LL^T
$$

Después se resuelven dos sistemas triangulares:

$$
Ly=-g
$$

$$
L^T\Delta X=y
$$

En el caso disperso, \(L\) también se almacena en un formato disperso.

---

### 5.7.32. Fill-in

Aunque \(H\) contenga muchos ceros, durante la factorización pueden aparecer nuevos elementos no nulos.

Este fenómeno se denomina:

```text
fill-in
```

Ejemplo conceptual:

```text
H original:
pocas conexiones

factor L:
conexiones adicionales
creadas por la eliminación
```

La cantidad de *fill-in* influye mucho en el tiempo y la memoria.

---

### 5.7.33. Orden de eliminación

El orden de las variables afecta al *fill-in*.

Dos órdenes diferentes pueden representar el mismo problema, pero producir factorizaciones con costes muy distintos.

```text
orden desfavorable
→ muchos nuevos bloques
→ más memoria
→ más operaciones

orden favorable
→ menos fill-in
→ resolución más rápida
```

---

### 5.7.34. Interpretación gráfica de la eliminación

Eliminar una variable conecta entre sí a sus vecinos restantes.

Si un nodo tiene vecinos:

```text
a
b
c
```

su eliminación puede crear conexiones:

```text
a-b
a-c
b-c
```

Por ello, eliminar primero nodos con muchos vecinos puede densificar el sistema rápidamente.

---

### 5.7.35. Ordenamientos aproximados

En sistemas dispersos se emplean heurísticas para reducir el *fill-in*.

La idea general es:

```text
elegir primero variables
cuya eliminación añada
pocas conexiones nuevas
```

No siempre se busca el orden óptimo exacto, porque encontrarlo puede ser costoso.

---

### 5.7.36. Complemento de Schur

En Bundle Adjustment o landmark SLAM:

$$
\begin{bmatrix}
H_{xx}&H_{xl}\\
H_{lx}&H_{ll}
\end{bmatrix}
\begin{bmatrix}
\Delta x\\
\Delta l
\end{bmatrix}
=
-
\begin{bmatrix}
g_x\\
g_l
\end{bmatrix}
$$

Si \(H_{ll}\) es fácil de invertir por bloques, pueden eliminarse los landmarks.

El sistema reducido es:

$$
\left(
H_{xx}
-
H_{xl}H_{ll}^{-1}H_{lx}
\right)
\Delta x
=
-
g_x
+
H_{xl}H_{ll}^{-1}g_l
$$

---

### 5.7.37. Por qué los landmarks son fáciles de eliminar

Si los landmarks no están conectados directamente entre sí, \(H_{ll}\) es bloque diagonal.

```text
landmark l0:
bloque propio

landmark l1:
bloque propio

landmark l2:
bloque propio
```

Cada bloque puede resolverse de forma independiente.

Esto convierte el complemento de Schur en una herramienta muy útil.

---

### 5.7.38. Ahorro de memoria

Supongamos una Hessiana con dimensión:

$$
N\times N
$$

Una representación densa almacena:

$$
N^2
$$

valores.

Una representación dispersa almacena aproximadamente:

$$
\operatorname{nnz}(H)
$$

valores, más sus índices.

Cuando:

$$
\operatorname{nnz}(H)\ll N^2
$$

el ahorro puede ser muy grande.

---

### 5.7.39. Escalabilidad

En una trayectoria con miles de poses, cada pose suele conectarse únicamente con:

- la pose anterior;
- la pose siguiente;
- algunos cierres de ciclo;
- algunas observaciones.

El número de conexiones crece mucho más lentamente que el número de pares posibles.

```text
pares posibles:
crecimiento cuadrático

conexiones reales:
crecimiento próximo al lineal
en muchos problemas
```

Esta localidad permite escalar.

---

### 5.7.40. Matrices por bloques

En SLAM conviene pensar en bloques, no en escalares aislados.

Para poses 2D:

```text
un bloque de variable:
3 componentes

un bloque de jacobiano:
3 × 3

un bloque de Hessiana:
3 × 3
```

Para poses 3D:

```text
un bloque de variable:
6 componentes locales

un bloque pose-pose:
6 × 6
```

Los landmarks pueden tener bloques de tamaño distinto.

---

### 5.7.41. Formato COO

El formato de coordenadas almacena tripletas:

```text
fila
columna
valor
```

Ejemplo:

```text
(0, 0, 5)
(0, 3, 2)
(1, 1, 7)
```

Es cómodo para construir una matriz acumulando contribuciones.

Después puede convertirse a otro formato más eficiente para resolver.

---

### 5.7.42. Formatos CSR y CSC

#### CSR

*Compressed Sparse Row* agrupa los elementos por filas.

Es útil para:

- multiplicaciones matriz-vector;
- acceso por filas;
- algunos solucionadores iterativos.

#### CSC

*Compressed Sparse Column* agrupa por columnas.

Es útil para:

- acceso por columnas;
- determinadas factorizaciones;
- interfaces con solucionadores directos dispersos.

---

### 5.7.43. Jacobianos analíticos, numéricos y automáticos

#### Analíticos

Se derivan manualmente.

```text
ventaja:
rápidos y precisos

riesgo:
errores de derivación
```

#### Numéricos

Se aproximan mediante diferencias finitas.

```text
ventaja:
fáciles de implementar

riesgo:
más evaluaciones y sensibilidad a epsilon
```

#### Diferenciación automática

El código del residuo se combina con reglas automáticas de derivación.

```text
ventaja:
reduce trabajo manual

coste:
mayor complejidad interna
```

---

### 5.7.44. Errores comunes

#### Construir una matriz densa por comodidad

Puede funcionar en ejemplos pequeños, pero no escala.

#### Perder el orden de las variables

Los bloques deben insertarse en las columnas correctas.

#### Confundir bloques cero con bloques pequeños

Un cero estructural expresa ausencia de dependencia.

#### Añadir bloques simétricos de forma incorrecta

Debe cumplirse:

$$
H_{ji}=H_{ij}^T
$$

#### Contar valores exactos en lugar del patrón

La dispersión debe analizarse según la estructura esperada.

#### Calcular la inversa explícita

Es preferible resolver el sistema.

#### Ignorar el fill-in

Una Hessiana dispersa puede producir una factorización mucho más densa.

#### Utilizar un orden de eliminación arbitrario

Puede aumentar mucho el coste.

#### Mezclar dimensiones de poses y landmarks

Los bloques no tienen siempre el mismo tamaño.

#### No comprobar la conectividad

Una componente desconectada puede introducir singularidades.

#### Olvidar el prior

El sistema puede conservar libertad de gauge.

#### Construir mal la matriz de información

Los pesos deben tener dimensiones compatibles con el residuo.

#### Duplicar contribuciones

Cada factor debe acumularse una vez.

#### No validar la simetría

Una Hessiana no simétrica suele indicar un error de ensamblaje.

#### Confundir jacobiano global y jacobiano local

Cada factor calcula pequeños bloques que después se insertan globalmente.

#### Dibujar solo valores y ocultar los bloques

La estructura por variables es esencial para interpretar SLAM.

---

### 5.7.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `07_matriz_dispersa_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/07_matriz_dispersa_slam.py)

El programa construye un pose graph en \(SE(2)\) formado por:

```text
6 poses

1 prior sobre x0

5 restricciones de odometría

2 cierres de ciclo
```

Después calcula:

```text
residuos de los factores

jacobianos locales

jacobiano global disperso

matriz de información global

Hessiana aproximada H = JᵀΩJ

gradiente g = JᵀΩe

patrones de dispersión escalares y por bloques

rango y nulidad con y sin prior

fill-in de diferentes órdenes de eliminación
```

La relación central es:

$$
\text{conectividad del grafo}
\longrightarrow
\text{dependencias locales}
\longrightarrow
\text{bloques no nulos de }J
\longrightarrow
\text{estructura dispersa de }H
$$

Los datos deterministas del ejemplo son:

```python
# ---------------------------------------------------------------------------

POSES_VERDADERAS = {
    "x0": np.array([0.00, 0.00, np.deg2rad(0.0)], dtype=float),
    "x1": np.array([1.35, 0.18, np.deg2rad(7.0)], dtype=float),
    "x2": np.array([2.62, 0.58, np.deg2rad(15.0)], dtype=float),
    "x3": np.array([3.70, 1.36, np.deg2rad(27.0)], dtype=float),
    "x4": np.array([4.25, 2.48, np.deg2rad(43.0)], dtype=float),
    "x5": np.array([3.55, 3.52, np.deg2rad(68.0)], dtype=float),
}

PERTURBACIONES_INICIALES = {
    "x0": np.array([0.00, 0.00, np.deg2rad(0.0)], dtype=float),
    "x1": np.array([0.06, -0.04, np.deg2rad(1.2)], dtype=float),
    "x2": np.array([0.10, -0.03, np.deg2rad(1.8)], dtype=float),
    "x3": np.array([0.12, 0.05, np.deg2rad(2.4)], dtype=float),
    "x4": np.array([0.05, 0.11, np.deg2rad(2.0)], dtype=float),
    "x5": np.array([-0.04, 0.12, np.deg2rad(1.5)], dtype=float),
}

POSE_PRIOR = np.array([0.0, 0.0, 0.0], dtype=float)
SIGMAS_PRIOR = np.array([0.08, 0.08, np.deg2rad(1.5)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.12, 0.12, np.deg2rad(3.0)], dtype=float)
SIGMAS_CIERRE = np.array([0.09, 0.09, np.deg2rad(2.0)], dtype=float)

ORDEN_FACTORES = [
    "prior_x0",
    "odom_01",
    "odom_12",
    "odom_23",
    "odom_34",
    "odom_45",
    "loop_50",
    "loop_14",
]

ORDEN_VARIABLES = ["x0", "x1", "x2", "x3", "x4", "x5"]

RUIDO_FACTORES = {
    "odom_01": np.array([0.015, -0.010, np.deg2rad(0.20)], dtype=float),
    "odom_12": np.array([-0.010, 0.008, np.deg2rad(-0.15)], dtype=float),
    "odom_23": np.array([0.012, 0.006, np.deg2rad(0.18)], dtype=float),
    "odom_34": np.array([-0.008, -0.012, np.deg2rad(-0.12)], dtype=float),
    "odom_45": np.array([0.006, 0.010, np.deg2rad(0.10)], dtype=float),
    "loop_50": np.array([0.045, -0.030, np.deg2rad(0.65)], dtype=float),
    "loop_14": np.array([-0.035, 0.025, np.deg2rad(-0.55)], dtype=float),
}

UMBRAL_NO_NULO = 1e-10
EPSILON_JACOBIANO = 1e-7


```

Las poses verdaderas son:

| Pose | \(x\) | \(y\) | Orientación |
|---|---:|---:|---:|
| `x0` | `0.000 m` | `0.000 m` | `0.000°` |
| `x1` | `1.350 m` | `0.180 m` | `7.000°` |
| `x2` | `2.620 m` | `0.580 m` | `15.000°` |
| `x3` | `3.700 m` | `1.360 m` | `27.000°` |
| `x4` | `4.250 m` | `2.480 m` | `43.000°` |
| `x5` | `3.550 m` | `3.520 m` | `68.000°` |

Las estimaciones iniciales incluyen perturbaciones pequeñas para que los residuos no sean todos nulos.

El orden de factores es:

```text
prior_x0
odom_01
odom_12
odom_23
odom_34
odom_45
loop_50
loop_14
```

El orden de las variables es:

```text
x0
x1
x2
x3
x4
x5
```

Cada pose tiene tres componentes:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

Por tanto, la dimensión del estado es:

$$
6\cdot3=18
$$

Cada uno de los ocho factores produce un residuo de tres componentes:

$$
8\cdot3=24
$$

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función transforma cualquier orientación al intervalo:

$$
[-\pi,\pi)
$$

Esto evita discontinuidades artificiales al comparar ángulos equivalentes.

---

#### Validación de una pose

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose (x, y, theta) y normaliza su orientación."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener exactamente tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

Cada pose debe:

- tener exactamente tres componentes;
- contener únicamente valores finitos;
- conservar la orientación normalizada.

---

#### Conversión entre poses y matrices de \(SE(2)\)

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose 2D en una matriz homogénea 3x3."""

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

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea válida en una pose 2D."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz de SE(2) debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-10):
        raise ValueError("La última fila no corresponde a una matriz homogénea.")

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

Una pose:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

se representa mediante:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

La función inversa recupera la traslación y calcula:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

---

#### Composición e inversión de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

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

La composición se calcula como:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

La inversa de:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

es:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Predicción relativa

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Calcula x_i^{-1} ⊕ x_j."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

La predicción de una medición entre \(x_i\) y \(x_j\) es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

Esta operación depende únicamente de las dos poses conectadas por el factor.

---

#### Residuo de una restricción relativa

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z_ij^{-1} ⊕ (x_i^{-1} ⊕ x_j)."""

    prediccion = calcular_prediccion_relativa(
        pose_origen,
        pose_destino,
    )
    error = componer_poses_se2(
        invertir_pose_se2(medicion),
        prediccion,
    )
    error[2] = normalizar_angulo(error[2])
    return error
```

El residuo binario es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

Por ello:

$$
e_{ij}=e_{ij}(x_i,x_j)
$$

y sus únicos bloques locales son:

$$
A_{ij}
=
\frac{\partial e_{ij}}
{\partial x_i}
$$

$$
B_{ij}
=
\frac{\partial e_{ij}}
{\partial x_j}
$$

---

#### Residuo del prior

```python
def calcular_residuo_prior(pose, medicion_prior):
    """Calcula prior^{-1} ⊕ x."""

    error = componer_poses_se2(
        invertir_pose_se2(medicion_prior),
        pose,
    )
    error[2] = normalizar_angulo(error[2])
    return error
```

El prior es un factor unario:

$$
e_0
=
z_0^{-1}\oplus x_0
$$

Solo depende de \(x_0\), por lo que su fila del jacobiano contiene un único bloque no nulo.

---

#### Covarianza diagonal

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se necesitan tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Las desviaciones estándar deben ser positivas y finitas.")

    return np.diag(sigmas**2)
```

A partir de:

$$
\sigma=
\begin{bmatrix}
\sigma_x\\
\sigma_y\\
\sigma_\theta
\end{bmatrix}
$$

se construye:

$$
\Sigma
=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

El ejemplo utiliza distintas incertidumbres para:

```text
prior
odometría
cierres de ciclo
```

---

#### Matriz de información

```python
def calcular_matriz_informacion(covarianza):
    """Invierte una covarianza simétrica definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe tener forma 3x3.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.any(np.linalg.eigvalsh(covarianza) <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    return np.linalg.inv(covarianza)
```

La información se obtiene mediante:

$$
\Omega=\Sigma^{-1}
$$

Antes de invertir se comprueba que la covarianza sea:

- \(3\times3\);
- simétrica;
- definida positiva.

---

#### Estimaciones iniciales

```python
def crear_estimaciones_iniciales():
    """Crea estimaciones ligeramente perturbadas respecto a la trayectoria real."""

    estimaciones = {}

    for nombre in ORDEN_VARIABLES:
        estimaciones[nombre] = validar_pose(
            POSES_VERDADERAS[nombre] + PERTURBACIONES_INICIALES[nombre],
            nombre=f"estimación {nombre}",
        )

    return estimaciones
```

Cada estimación se obtiene sumando una perturbación determinista:

$$
x_i^{(0)}
=
x_i^{\mathrm{verdadera}}
+
\delta x_i
$$

Las orientaciones se normalizan después de aplicar la perturbación.

---

#### Creación de una medición relativa

```python
def crear_medicion_relativa(origen, destino, ruido):
    """Genera una medición relativa determinista a partir de poses verdaderas."""

    medicion_ideal = calcular_prediccion_relativa(
        POSES_VERDADERAS[origen],
        POSES_VERDADERAS[destino],
    )
    return componer_poses_se2(medicion_ideal, ruido)
```

La medición ideal es:

$$
z_{ij}^{\mathrm{ideal}}
=
(x_i^{\mathrm{verdadera}})^{-1}
\oplus
x_j^{\mathrm{verdadera}}
$$

Después se añade un error determinista:

$$
z_{ij}
=
z_{ij}^{\mathrm{ideal}}
\oplus
\delta z_{ij}
$$

Esto permite reproducir exactamente las mismas matrices en todas las ejecuciones.

---

#### Creación del pose graph

```python
def crear_pose_graph():
    """Construye seis poses, un prior, odometría y dos cierres de ciclo."""

    graph = nx.Graph()
    estimaciones = crear_estimaciones_iniciales()

    for nombre in ORDEN_VARIABLES:
        graph.add_node(
            nombre,
            node_type="pose",
            dimension=3,
            estimate=estimaciones[nombre].copy(),
            true_pose=POSES_VERDADERAS[nombre].copy(),
            label=nombre,
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    info_prior = calcular_matriz_informacion(cov_prior)

    graph.add_node(
        "prior_x0",
        node_type="prior_factor",
        factor_type="unary_prior",
        dimension=3,
        measurement=POSE_PRIOR.copy(),
        covariance=cov_prior,
        information=info_prior,
        label="prior",
    )
    graph.add_edge(
        "prior_x0",
        "x0",
        factor_name="prior_x0",
        factor_type="prior",
        variables=("x0",),
        measurement=POSE_PRIOR.copy(),
        covariance=cov_prior,
        information=info_prior,
    )

    factores_binarios = [
        ("odom_01", "x0", "x1", "odometry"),
        ("odom_12", "x1", "x2", "odometry"),
        ("odom_23", "x2", "x3", "odometry"),
        ("odom_34", "x3", "x4", "odometry"),
        ("odom_45", "x4", "x5", "odometry"),
        ("loop_50", "x5", "x0", "loop_closure"),
        ("loop_14", "x1", "x4", "loop_closure"),
    ]

    for factor_name, origen, destino, factor_type in factores_binarios:
        sigmas = (
            SIGMAS_ODOMETRIA
            if factor_type == "odometry"
            else SIGMAS_CIERRE
        )
        covarianza = crear_covarianza_diagonal(sigmas)
        informacion = calcular_matriz_informacion(covarianza)
        medicion = crear_medicion_relativa(
            origen,
            destino,
            RUIDO_FACTORES[factor_name],
        )

        graph.add_edge(
            origen,
            destino,
            factor_name=factor_name,
            factor_type=factor_type,
            variables=(origen, destino),
            measurement=medicion,
            covariance=covarianza,
            information=informacion,
        )

    graph.graph.update(
        {
            "factor_order": list(ORDEN_FACTORES),
            "variable_order": list(ORDEN_VARIABLES),
            "state_dimension": 3 * len(ORDEN_VARIABLES),
            "residual_dimension": 3 * len(ORDEN_FACTORES),
            "reference_frame": "x0 anclada mediante prior",
        }
    )

    return graph
```

El grafo contiene la cadena principal:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
```

El prior se conecta únicamente con `x0`:

```text
prior_x0 ─ x0
```

Los cierres de ciclo son:

```text
loop_50:
x5 ─ x0

loop_14:
x1 ─ x4
```

La estructura completa puede resumirse como:

```text
prior ─ x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
          ╲    ╲____________╱     ╱
           ╲_____________________╱
```

Cada nodo de pose almacena:

```text
node_type
dimension
estimate
true_pose
label
```

Cada factor almacena:

```text
factor_name
factor_type
variables
measurement
covariance
information
```

Los metadatos globales incluyen:

```text
orden de factores
orden de variables
dimensión del estado
dimensión del residuo
sistema de referencia
```

---

#### Extracción de estimaciones

```python
def obtener_estimaciones(graph):
    """Extrae las poses optimizables en un diccionario independiente."""

    return {
        nombre: validar_pose(graph.nodes[nombre]["estimate"], nombre)
        for nombre in ORDEN_VARIABLES
    }
```

La función devuelve un diccionario independiente con las seis poses optimizables.

El factor prior no forma parte del vector de estado.

---

#### Recuperación de un factor

```python
def obtener_factor(graph, factor_name):
    """Recupera los datos de un factor usando su nombre estable."""

    if factor_name == "prior_x0":
        datos = graph.get_edge_data("prior_x0", "x0")
        return dict(datos)

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("factor_name") == factor_name:
            resultado = dict(datos)
            resultado["origin"] = origen
            resultado["target"] = destino
            return resultado

    raise KeyError(f"No existe el factor {factor_name!r}.")
```

Los factores se recuperan mediante nombres estables.

Para los factores binarios se añaden también las etiquetas:

```text
origin
target
```

Esto permite consultar cualquier restricción sin depender del orden interno de `NetworkX`.

---

#### Cálculo del residuo de un factor

```python
def calcular_residuo_factor(graph, factor_name, estimaciones):
    """Evalúa el residuo de un factor con las estimaciones indicadas."""

    factor = obtener_factor(graph, factor_name)

    if factor_name == "prior_x0":
        return calcular_residuo_prior(
            estimaciones["x0"],
            factor["measurement"],
        )

    origen, destino = factor["variables"]
    return calcular_residuo_relativo(
        estimaciones[origen],
        estimaciones[destino],
        factor["measurement"],
    )
```

La función distingue dos casos:

```text
prior:
residuo unario sobre x0

odometría o cierre:
residuo binario entre dos poses
```

Los residuos calculados con las estimaciones iniciales son:

| Factor | Tipo | Variables | Residuo |
|---|---|---|---|
| `prior_x0` | `prior` | `x0` | `(0.000000, 0.000000, 0.000000°)` |
| `odom_01` | `odometry` | `x0`, `x1` | `(0.039549, -0.037152, 1.000000°)` |
| `odom_12` | `odometry` | `x1`, `x2` | `(0.052215, -0.037292, 0.750000°)` |
| `odom_23` | `odometry` | `x2`, `x3` | `(0.049887, 0.012863, 0.420000°)` |
| `odom_34` | `odometry` | `x3`, `x4` | `(0.019027, 0.054791, -0.280000°)` |
| `odom_45` | `odometry` | `x4`, `x5` | `(0.008527, 0.052844, -0.600000°)` |
| `loop_50` | `loop_closure` | `x5`, `x0` | `(-0.099039, 0.004252, -2.150000°)` |
| `loop_14` | `loop_closure` | `x1`, `x4` | `(0.125280, 0.013509, 1.350000°)` |

---

#### Jacobianos locales numéricos

```python
def calcular_jacobiano_local_numerico(
    graph,
    factor_name,
    estimaciones,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula los bloques locales del factor mediante diferencias centrales."""

    epsilon = float(epsilon)

    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    variables = tuple(factor["variables"])
    bloques = {}

    for variable in variables:
        bloque = np.zeros((3, 3), dtype=float)

        for componente in range(3):
            positivas = {
                nombre: pose.copy()
                for nombre, pose in estimaciones.items()
            }
            negativas = {
                nombre: pose.copy()
                for nombre, pose in estimaciones.items()
            }

            positivas[variable][componente] += epsilon
            negativas[variable][componente] -= epsilon
            positivas[variable][2] = normalizar_angulo(
                positivas[variable][2]
            )
            negativas[variable][2] = normalizar_angulo(
                negativas[variable][2]
            )

            residuo_positivo = calcular_residuo_factor(
                graph,
                factor_name,
                positivas,
            )
            residuo_negativo = calcular_residuo_factor(
                graph,
                factor_name,
                negativas,
            )

            diferencia = residuo_positivo - residuo_negativo
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[variable] = bloque

    return bloques
```

Cada bloque se calcula mediante diferencias centrales:

$$
\frac{\partial e_k}{\partial x_{i,q}}
\approx
\frac{
e_k(x_{i,q}+\varepsilon)
-
e_k(x_{i,q}-\varepsilon)
}{
2\varepsilon
}
$$

con:

```text
epsilon = 1e-7
```

Para un prior se genera un bloque:

$$
J_{\mathrm{prior}}
=
\begin{bmatrix}
P_0
\end{bmatrix}
$$

Para una restricción binaria se generan dos:

$$
J_{ij}
=
\begin{bmatrix}
A_{ij}&B_{ij}
\end{bmatrix}
$$

Las normas de los bloques calculados son:

| Factor | Bloques locales y norma de Frobenius |
|---|---|
| `prior_x0` | `x0`: `1.732050807` |
| `odom_01` | `x0`: `2.237789085`<br>`x1`: `1.732050807` |
| `odom_12` | `x1`: `2.210022623`<br>`x2`: `1.732050806` |
| `odom_23` | `x2`: `2.224769648`<br>`x3`: `1.732050805` |
| `odom_34` | `x3`: `2.150069764`<br>`x4`: `1.732050807` |
| `odom_45` | `x4`: `2.174074514`<br>`x5`: `1.732050809` |
| `loop_50` | `x5`: `5.345063157`<br>`x0`: `1.732050806` |
| `loop_14` | `x1`: `4.165885252`<br>`x4`: `1.732050806` |

---

#### Ensamblaje del sistema disperso

```python
def ensamblar_sistema_disperso(graph, estimaciones):
    """Ensambla e, J, Omega, H=JᵀOmegaJ y g=JᵀOmegae."""

    numero_factores = len(ORDEN_FACTORES)
    numero_variables = len(ORDEN_VARIABLES)
    dimension_residuo = 3 * numero_factores
    dimension_estado = 3 * numero_variables

    residuos = np.zeros(dimension_residuo, dtype=float)
    jacobiano = sparse.lil_matrix(
        (dimension_residuo, dimension_estado),
        dtype=float,
    )
    bloques_informacion = []
    jacobianos_locales = {}
    dependencias = {}

    indices_variables = {
        nombre: 3 * indice
        for indice, nombre in enumerate(ORDEN_VARIABLES)
    }

    for indice_factor, factor_name in enumerate(ORDEN_FACTORES):
        fila = 3 * indice_factor
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(
            graph,
            factor_name,
            estimaciones,
        )
        bloques = calcular_jacobiano_local_numerico(
            graph,
            factor_name,
            estimaciones,
        )

        residuos[fila : fila + 3] = residuo
        jacobianos_locales[factor_name] = {
            nombre: bloque.copy()
            for nombre, bloque in bloques.items()
        }
        dependencias[factor_name] = tuple(factor["variables"])

        for variable, bloque in bloques.items():
            columna = indices_variables[variable]
            jacobiano[
                fila : fila + 3,
                columna : columna + 3,
            ] = bloque

        bloques_informacion.append(
            sparse.csr_matrix(factor["information"])
        )

    jacobiano = jacobiano.tocsr()
    informacion = sparse.block_diag(
        bloques_informacion,
        format="csr",
    )
    hessiana = (jacobiano.T @ informacion @ jacobiano).tocsr()
    gradiente = np.asarray(
        jacobiano.T @ (informacion @ residuos),
        dtype=float,
    ).reshape(-1)

    coste = 0.5 * float(residuos @ (informacion @ residuos))

    return {
        "residuals": residuos,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "local_jacobians": jacobianos_locales,
        "dependencies": dependencias,
        "variable_indices": indices_variables,
    }
```

Esta es la función principal del apartado.

Primero reserva:

$$
e\in\mathbb{R}^{24}
$$

y un jacobiano disperso:

$$
J\in\mathbb{R}^{24\times18}
$$

Para cada factor:

1. calcula el residuo;
2. calcula sus bloques locales;
3. inserta el residuo en tres filas;
4. inserta cada bloque en las columnas de su variable;
5. añade la información del factor a una lista de bloques.

La información global es bloque diagonal:

$$
\Omega
=
\operatorname{diag}
\left(
\Omega_0,
\Omega_{01},
\ldots,
\Omega_{14}
\right)
$$

Después se calculan:

$$
H
=
J^T\Omega J
$$

$$
g
=
J^T\Omega e
$$

y el coste:

$$
F
=
\frac{1}{2}
e^T\Omega e
$$

El sistema obtenido tiene:

```text
e:
forma (24,)

J:
forma (24, 18)

Omega:
forma (24, 24)

H:
forma (18, 18)

g:
forma (18,)
```

El coste calculado es:


$$
F
=
3.066927058
$$

La norma del gradiente es:

$$
\lVert g
Vert_2
=
90.502197519
$$

---

#### Jacobiano global numérico independiente

```python
def construir_jacobiano_global_numerico(
    graph,
    estimaciones,
    incluir_prior=True,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula un jacobiano global independiente para validar el ensamblaje."""

    factores = (
        list(ORDEN_FACTORES)
        if incluir_prior
        else list(ORDEN_FACTORES[1:])
    )
    vector_base = np.concatenate(
        [estimaciones[nombre] for nombre in ORDEN_VARIABLES]
    )

    def vector_residuos(vector_estado):
        poses = {}
        for indice, nombre in enumerate(ORDEN_VARIABLES):
            inicio = 3 * indice
            poses[nombre] = validar_pose(
                vector_estado[inicio : inicio + 3],
                nombre,
            )
        return np.concatenate(
            [
                calcular_residuo_factor(graph, factor, poses)
                for factor in factores
            ]
        )

    jacobiano = np.zeros(
        (3 * len(factores), vector_base.size),
        dtype=float,
    )

    for columna in range(vector_base.size):
        positivo = vector_base.copy()
        negativo = vector_base.copy()
        positivo[columna] += epsilon
        negativo[columna] -= epsilon

        residuo_positivo = vector_residuos(positivo)
        residuo_negativo = vector_residuos(negativo)
        diferencia = residuo_positivo - residuo_negativo

        for inicio in range(2, diferencia.size, 3):
            diferencia[inicio] = normalizar_angulo(diferencia[inicio])

        jacobiano[:, columna] = diferencia / (2.0 * epsilon)

    return jacobiano
```

Esta función perturba directamente cada una de las 18 componentes del estado global.

Se utiliza como comprobación independiente del ensamblaje por bloques.

Con prior:

$$
J_{\mathrm{con}}
\in
\mathbb{R}^{24\times18}
$$

Sin prior:

$$
J_{\mathrm{sin}}
\in
\mathbb{R}^{21\times18}
$$

La validación exige que el jacobiano ensamblado coincida con el calculado globalmente mediante diferencias finitas.

---

#### Patrón de dispersión escalar

```python
def calcular_patron_dispersion(matriz, umbral=UMBRAL_NO_NULO):
    """Devuelve una matriz binaria que marca los elementos no nulos."""

    if sparse.issparse(matriz):
        densa = matriz.toarray()
    else:
        densa = np.asarray(matriz, dtype=float)

    if densa.ndim != 2:
        raise ValueError("La matriz debe ser bidimensional.")

    return np.abs(densa) > float(umbral)
```

Se marca como no nulo todo elemento que cumpla:

$$
|m_{ij}|>10^{-10}
$$

El resultado es una matriz booleana:

```text
True:
elemento no nulo

False:
elemento considerado cero
```

---

#### Métricas de dispersión

```python
def calcular_metricas_dispersion(matriz, umbral=UMBRAL_NO_NULO):
    """Calcula forma, nnz, densidad y dispersión."""

    patron = calcular_patron_dispersion(matriz, umbral)
    total = int(patron.size)
    nnz = int(np.count_nonzero(patron))
    densidad = nnz / total if total else 0.0

    return {
        "shape": tuple(int(valor) for valor in patron.shape),
        "nnz": nnz,
        "total": total,
        "density": float(densidad),
        "sparsity": float(1.0 - densidad),
    }
```

Para una matriz \(M\):

$$
\operatorname{nnz}(M)
=
\text{número de elementos no nulos}
$$

La densidad es:

$$
d(M)
=
\frac{
\operatorname{nnz}(M)
}{
\operatorname{filas}(M)
\operatorname{columnas}(M)
}
$$

La dispersión es:

$$
s(M)=1-d(M)
$$

Los resultados escalares son:

| Matriz | Forma | Elementos no nulos | Total | Densidad | Dispersión |
|---|---:|---:|---:|---:|---:|
| $J$ | `(24, 18)` | `87` | `432` | `20.14%` | `79.86%` |
| $H$ | `(18, 18)` | `152` | `324` | `46.91%` | `53.09%` |

---

#### Patrón por bloques del jacobiano

```python
def calcular_patron_bloques_jacobiano(dependencias):
    """Marca qué factores dependen de qué variables."""

    patron = np.zeros(
        (len(ORDEN_FACTORES), len(ORDEN_VARIABLES)),
        dtype=bool,
    )

    for fila, factor_name in enumerate(ORDEN_FACTORES):
        for variable in dependencias[factor_name]:
            patron[fila, ORDEN_VARIABLES.index(variable)] = True

    return patron
```

El patrón por bloques tiene:

```text
8 filas:
una por factor

6 columnas:
una por pose
```

Un bloque se marca como no nulo cuando el factor depende de la variable.

El patrón obtenido es:

| Factor | `x0` | `x1` | `x2` | `x3` | `x4` | `x5` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| `prior_x0` | ■ | · | · | · | · | · |
| `odom_01` | ■ | ■ | · | · | · | · |
| `odom_12` | · | ■ | ■ | · | · | · |
| `odom_23` | · | · | ■ | ■ | · | · |
| `odom_34` | · | · | · | ■ | ■ | · |
| `odom_45` | · | · | · | · | ■ | ■ |
| `loop_50` | ■ | · | · | · | · | ■ |
| `loop_14` | · | ■ | · | · | ■ | · |

El número de bloques no nulos es:

```text
15 de 48
```

---

#### Patrón por bloques de la Hessiana

```python
def calcular_patron_bloques_hessiana(graph):
    """Construye el patrón pose-pose inducido por los factores."""

    patron = np.eye(len(ORDEN_VARIABLES), dtype=bool)

    for factor_name in ORDEN_FACTORES[1:]:
        factor = obtener_factor(graph, factor_name)
        origen, destino = factor["variables"]
        i = ORDEN_VARIABLES.index(origen)
        j = ORDEN_VARIABLES.index(destino)
        patron[i, j] = True
        patron[j, i] = True

    return patron
```

La diagonal se marca para cada pose.

Cada restricción binaria añade:

```text
bloque Hii
bloque Hij
bloque Hji
bloque Hjj
```

El patrón pose-pose obtenido es:

| Variable | `x0` | `x1` | `x2` | `x3` | `x4` | `x5` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|
| `x0` | ■ | ■ | · | · | · | ■ |
| `x1` | ■ | ■ | ■ | · | ■ | · |
| `x2` | · | ■ | ■ | ■ | · | · |
| `x3` | · | · | ■ | ■ | ■ | · |
| `x4` | · | ■ | · | ■ | ■ | ■ |
| `x5` | ■ | · | · | · | ■ | ■ |

El número de bloques no nulos es:

```text
20 de 36
```

La simetría puede verse directamente:

$$
H_{ji}=H_{ij}^T
$$

---

#### Grafo de adyacencia de la Hessiana

```python
def construir_grafo_hessiana(graph):
    """Crea el grafo de adyacencia por bloques de la Hessiana."""

    h_graph = nx.Graph()
    h_graph.add_nodes_from(ORDEN_VARIABLES)

    for factor_name in ORDEN_FACTORES[1:]:
        factor = obtener_factor(graph, factor_name)
        origen, destino = factor["variables"]
        h_graph.add_edge(origen, destino, factor_name=factor_name)

    return h_graph
```

La Hessiana por bloques también puede interpretarse como un grafo:

```text
variable:
nodo

bloque Hij no nulo:
arista entre xi y xj
```

Los factores binarios determinan las aristas iniciales de este grafo.

---

#### Eliminación simbólica y fill-in

```python
def simular_eliminacion_simbolica(h_graph, orden):
    """Simula eliminación por bloques y cuenta las aristas de fill-in."""

    orden = list(orden)

    if set(orden) != set(h_graph.nodes()) or len(orden) != h_graph.number_of_nodes():
        raise ValueError("El orden debe contener todas las variables una vez.")

    trabajo = nx.Graph(h_graph)
    fill_edges = []
    history = []

    for paso, variable in enumerate(orden):
        vecinos = sorted(trabajo.neighbors(variable))
        nuevos = []

        for indice, origen in enumerate(vecinos):
            for destino in vecinos[indice + 1 :]:
                if not trabajo.has_edge(origen, destino):
                    trabajo.add_edge(origen, destino, fill_in=True)
                    arista = tuple(sorted((origen, destino)))
                    fill_edges.append(arista)
                    nuevos.append(arista)

        history.append(
            {
                "step": paso,
                "variable": variable,
                "neighbors": vecinos,
                "new_fill_edges": nuevos,
                "cumulative_fill_edges": list(fill_edges),
            }
        )
        trabajo.remove_node(variable)

    return {
        "order": orden,
        "fill_edges": fill_edges,
        "fill_count": len(fill_edges),
        "history": history,
    }
```

Cuando se elimina una variable, sus vecinos restantes deben conectarse entre sí.

Si una conexión todavía no existe, aparece una arista de:

```text
fill-in
```

La función registra en cada paso:

```text
variable eliminada
vecinos actuales
nuevas conexiones
fill-in acumulado
```

---

#### Orden de mínimo grado

```python
def calcular_orden_minimo_grado(h_graph):
    """Calcula una heurística sencilla de mínimo grado dinámico."""

    trabajo = nx.Graph(h_graph)
    orden = []

    while trabajo.nodes:
        variable = min(
            trabajo.nodes,
            key=lambda nodo: (trabajo.degree[nodo], nodo),
        )
        vecinos = list(trabajo.neighbors(variable))

        for indice, origen in enumerate(vecinos):
            for destino in vecinos[indice + 1 :]:
                trabajo.add_edge(origen, destino)

        orden.append(variable)
        trabajo.remove_node(variable)

    return orden
```

La heurística selecciona en cada paso la variable con menor grado actual.

Antes de eliminarla, conecta entre sí a sus vecinos, simulando el efecto de la factorización.

El orden calculado es:

```text
x0 → x2 → x3 → x1 → x4 → x5
```

---

#### Comparación de órdenes de eliminación

El orden favorable produce:

```text
orden: x0 → x2 → x3 → x1 → x4 → x5
fill-in: 2
aristas nuevas: x1-x5, x1-x3
```

El orden desfavorable produce:

```text
orden: x1 → x4 → x0 → x2 → x3 → x5
fill-in: 6
aristas nuevas: x0-x2, x0-x4, x2-x4, x0-x3, x2-x5, x3-x5
```

La topología del problema es la misma, pero el coste de la factorización puede cambiar según el orden.

---

#### Rango y libertad de gauge

```python
def analizar_rango_y_gauge(graph, estimaciones, sistema):
    """Compara el rango del jacobiano con y sin prior."""

    jacobiano_con_prior = sistema["jacobian"].toarray()
    jacobiano_sin_prior = construir_jacobiano_global_numerico(
        graph,
        estimaciones,
        incluir_prior=False,
    )

    rango_con = int(np.linalg.matrix_rank(jacobiano_con_prior, tol=1e-7))
    rango_sin = int(np.linalg.matrix_rank(jacobiano_sin_prior, tol=1e-7))
    dimension_estado = jacobiano_con_prior.shape[1]

    return {
        "with_prior": {
            "rank": rango_con,
            "nullity": dimension_estado - rango_con,
            "shape": jacobiano_con_prior.shape,
        },
        "without_prior": {
            "rank": rango_sin,
            "nullity": dimension_estado - rango_sin,
            "shape": jacobiano_sin_prior.shape,
        },
    }
```

Sin el prior se eliminan las tres filas del factor absoluto.

El pose graph relativo conserva tres libertades globales en \(SE(2)\):

```text
traslación global en x

traslación global en y

rotación global
```

Los resultados son:

| Situación | Forma del jacobiano | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(21, 18)` | `15` | `3` |
| Con prior | `(24, 18)` | `18` | `0` |

El prior sobre `x0` recupera el rango completo del estado.

---

#### Análisis completo de la estructura dispersa

```python
def analizar_estructura_dispersa(graph, sistema, estimaciones):
    """Calcula métricas escalares, por bloques, rango y fill-in."""

    j_metrics = calcular_metricas_dispersion(sistema["jacobian"])
    h_metrics = calcular_metricas_dispersion(sistema["hessian"])
    j_block_pattern = calcular_patron_bloques_jacobiano(
        sistema["dependencies"]
    )
    h_block_pattern = calcular_patron_bloques_hessiana(graph)

    h_graph = construir_grafo_hessiana(graph)
    orden_bueno = calcular_orden_minimo_grado(h_graph)
    orden_malo = ["x1", "x4", "x0", "x2", "x3", "x5"]
    eliminacion_buena = simular_eliminacion_simbolica(
        h_graph,
        orden_bueno,
    )
    eliminacion_mala = simular_eliminacion_simbolica(
        h_graph,
        orden_malo,
    )

    h_densa = sistema["hessian"].toarray()
    valores_singulares = np.linalg.svd(h_densa, compute_uv=False)
    positivos = valores_singulares[valores_singulares > 1e-10]
    condicion = (
        float(positivos[0] / positivos[-1])
        if positivos.size
        else float("inf")
    )

    return {
        "jacobian_metrics": j_metrics,
        "hessian_metrics": h_metrics,
        "jacobian_pattern": calcular_patron_dispersion(
            sistema["jacobian"]
        ),
        "hessian_pattern": calcular_patron_dispersion(
            sistema["hessian"]
        ),
        "jacobian_block_pattern": j_block_pattern,
        "hessian_block_pattern": h_block_pattern,
        "block_jacobian_nnz": int(np.count_nonzero(j_block_pattern)),
        "block_jacobian_total": int(j_block_pattern.size),
        "block_hessian_nnz": int(np.count_nonzero(h_block_pattern)),
        "block_hessian_total": int(h_block_pattern.size),
        "condition_number": condicion,
        "gauge": analizar_rango_y_gauge(graph, estimaciones, sistema),
        "good_elimination": eliminacion_buena,
        "bad_elimination": eliminacion_mala,
    }
```

La función reúne:

```text
métricas de J

métricas de H

patrones escalares

patrones por bloques

número de bloques no nulos

número de condición

rango y gauge

orden favorable

orden desfavorable

fill-in de ambos órdenes
```

El número de condición calculado para $H$ es:


$$
\kappa(H)
pprox
824.133279
$$

---

#### Serialización de matrices

```python
def _serializar_matriz(matriz):
    if sparse.issparse(matriz):
        matriz = matriz.toarray()
    return np.asarray(matriz).tolist()
```

Esta función convierte matrices densas o dispersas en listas independientes.

No dibuja ninguna figura; únicamente prepara los datos calculados para conservarlos en cada estado.

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    graph,
    sistema,
    analysis,
    visible_poses=0,
    visible_factors=0,
    active_factor=None,
    show_jacobian=False,
    show_hessian=False,
    show_block_grid=False,
    show_fill_in=False,
    elimination=None,
    elimination_step=None,
    show_connections=False,
):
    """Crea un fotograma autocontenido sin dibujarlo."""

    factor_names = list(ORDEN_FACTORES)
    variable_names = list(ORDEN_VARIABLES)

    active_j_blocks = []
    active_h_blocks = []

    if active_factor in factor_names:
        fila = factor_names.index(active_factor)
        for variable in sistema["dependencies"][active_factor]:
            columna = variable_names.index(variable)
            active_j_blocks.append((fila, columna))
            active_h_blocks.append((columna, columna))

        variables = sistema["dependencies"][active_factor]
        if len(variables) == 2:
            i = variable_names.index(variables[0])
            j = variable_names.index(variables[1])
            active_h_blocks.extend([(i, j), (j, i)])

    fill_edges = []
    eliminated_variables = []
    active_elimination_variable = None

    if elimination is not None and elimination_step is not None:
        step = min(
            int(elimination_step),
            len(elimination["history"]) - 1,
        )
        record = elimination["history"][step]
        fill_edges = list(record["cumulative_fill_edges"])
        eliminated_variables = elimination["order"][:step]
        active_elimination_variable = record["variable"]

    poses = {
        nombre: _serializar_matriz(graph.nodes[nombre]["estimate"])
        for nombre in variable_names
    }

    factors = []
    for factor_name in factor_names:
        factor = obtener_factor(graph, factor_name)
        factors.append(
            {
                "name": factor_name,
                "type": factor["factor_type"],
                "variables": list(factor["variables"]),
            }
        )

    return {
        "phase": phase,
        "message": message,
        "poses": poses,
        "factors": factors,
        "factor_names": factor_names,
        "variable_names": variable_names,
        "visible_poses": int(visible_poses),
        "visible_factors": int(visible_factors),
        "active_factor": active_factor,
        "show_jacobian": bool(show_jacobian),
        "show_hessian": bool(show_hessian),
        "show_block_grid": bool(show_block_grid),
        "show_fill_in": bool(show_fill_in),
        "show_connections": bool(show_connections),
        "jacobian_pattern": _serializar_matriz(
            analysis["jacobian_pattern"]
        ),
        "hessian_pattern": _serializar_matriz(
            analysis["hessian_pattern"]
        ),
        "jacobian_block_pattern": _serializar_matriz(
            analysis["jacobian_block_pattern"]
        ),
        "hessian_block_pattern": _serializar_matriz(
            analysis["hessian_block_pattern"]
        ),
        "active_j_blocks": [list(item) for item in active_j_blocks],
        "active_h_blocks": [list(item) for item in active_h_blocks],
        "fill_edges": [list(item) for item in fill_edges],
        "eliminated_variables": list(eliminated_variables),
        "active_elimination_variable": active_elimination_variable,
        "metrics": {
            "state_dimension": int(sistema["jacobian"].shape[1]),
            "residual_dimension": int(sistema["jacobian"].shape[0]),
            "factor_count": len(factor_names),
            "pose_count": len(variable_names),
            "cost": float(sistema["cost"]),
            "gradient_norm": float(np.linalg.norm(sistema["gradient"])),
            "jacobian_shape": list(analysis["jacobian_metrics"]["shape"]),
            "jacobian_nnz": int(analysis["jacobian_metrics"]["nnz"]),
            "jacobian_density": float(
                analysis["jacobian_metrics"]["density"]
            ),
            "hessian_shape": list(analysis["hessian_metrics"]["shape"]),
            "hessian_nnz": int(analysis["hessian_metrics"]["nnz"]),
            "hessian_density": float(
                analysis["hessian_metrics"]["density"]
            ),
            "block_jacobian_nnz": int(
                analysis["block_jacobian_nnz"]
            ),
            "block_jacobian_total": int(
                analysis["block_jacobian_total"]
            ),
            "block_hessian_nnz": int(
                analysis["block_hessian_nnz"]
            ),
            "block_hessian_total": int(
                analysis["block_hessian_total"]
            ),
            "rank_without_prior": int(
                analysis["gauge"]["without_prior"]["rank"]
            ),
            "nullity_without_prior": int(
                analysis["gauge"]["without_prior"]["nullity"]
            ),
            "rank_with_prior": int(
                analysis["gauge"]["with_prior"]["rank"]
            ),
            "nullity_with_prior": int(
                analysis["gauge"]["with_prior"]["nullity"]
            ),
            "condition_number": float(analysis["condition_number"]),
            "good_fill_count": int(
                analysis["good_elimination"]["fill_count"]
            ),
            "bad_fill_count": int(
                analysis["bad_elimination"]["fill_count"]
            ),
            "good_order": list(
                analysis["good_elimination"]["order"]
            ),
            "bad_order": list(
                analysis["bad_elimination"]["order"]
            ),
        },
    }
```

Cada estado guarda:

```text
poses

factores visibles

factor activo

patrón de J

patrón de H

bloques activos

aristas de fill-in

variables eliminadas

métricas del sistema
```

Cuando un factor está activo, se identifican automáticamente sus bloques en $J$ y sus contribuciones simétricas en $H$.

---

#### Secuencia completa de estados

```python
def crear_estados_animacion(graph, sistema, analysis):
    """Crea una secuencia didáctica completa para el apartado 5.7."""

    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    graph=graph,
                    sistema=sistema,
                    analysis=analysis,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Cada factor depende de pocas variables: esa localidad crea matrices dispersas.",
        repeat=3,
    )

    for count in range(1, len(ORDEN_VARIABLES) + 1):
        add(
            "poses",
            "Se incorporan las poses que forman el vector global de estado.",
            visible_poses=count,
        )

    add(
        "prior",
        "El prior solo depende de x0 y ocupa un único bloque del jacobiano.",
        repeat=3,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=1,
        active_factor="prior_x0",
        show_jacobian=True,
        show_block_grid=True,
    )

    for factor_index, factor_name in enumerate(ORDEN_FACTORES[1:], start=2):
        factor = obtener_factor(graph, factor_name)
        variables = factor["variables"]
        factor_type = factor["factor_type"]
        message = (
            f"{factor_name} conecta {variables[0]} y {variables[1]}: "
            "solo aparecen dos bloques en su fila."
        )
        if factor_type == "loop_closure":
            message = (
                f"{factor_name} es un cierre de ciclo: añade bloques "
                "alejados en la estructura."
            )

        add(
            "factor",
            message,
            repeat=2,
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=factor_index,
            active_factor=factor_name,
            show_jacobian=True,
            show_block_grid=True,
        )

    add(
        "jacobian",
        "El jacobiano global es grande, pero la mayoría de sus bloques son cero.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_block_grid=True,
    )

    add(
        "normal_equations",
        "Gauss-Newton forma H=JᵀΩJ y g=JᵀΩe mediante contribuciones locales.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
    )

    for factor_index, factor_name in enumerate(ORDEN_FACTORES):
        add(
            "assembly",
            "Cada factor añade pequeños bloques simétricos a la Hessiana global.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            active_factor=factor_name,
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
        )

    add(
        "gauge",
        "Sin prior quedan tres direcciones de gauge; con prior el sistema recupera rango completo.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        active_factor="prior_x0",
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
    )

    good_elimination = analysis["good_elimination"]
    for step in range(len(good_elimination["history"])):
        add(
            "good_elimination",
            "Un orden de mínimo grado reduce las conexiones nuevas durante la eliminación.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
            show_fill_in=True,
            elimination=good_elimination,
            elimination_step=step,
        )

    bad_elimination = analysis["bad_elimination"]
    for step in range(len(bad_elimination["history"])):
        add(
            "bad_elimination",
            "Un orden desfavorable crea más fill-in y aumenta el coste de la factorización.",
            visible_poses=len(ORDEN_VARIABLES),
            visible_factors=len(ORDEN_FACTORES),
            show_jacobian=True,
            show_hessian=True,
            show_block_grid=True,
            show_fill_in=True,
            elimination=bad_elimination,
            elimination_step=step,
        )

    add(
        "connections",
        "GTSAM, g2o y Ceres explotan esta estructura local y dispersa.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
        show_connections=True,
    )

    add(
        "summary",
        "La topología del grafo se convierte directamente en el patrón de J y H.",
        repeat=4,
        visible_poses=len(ORDEN_VARIABLES),
        visible_factors=len(ORDEN_FACTORES),
        show_jacobian=True,
        show_hessian=True,
        show_block_grid=True,
        show_connections=True,
    )

    for index, state in enumerate(states, start=1):
        state["step"] = index
        state["total_steps"] = len(states)

    return states
```

La secuencia muestra:

1. la idea de dependencia local;
2. la aparición de las seis poses;
3. el bloque producido por el prior;
4. los dos bloques de cada restricción de odometría;
5. los bloques alejados producidos por los cierres;
6. el jacobiano global;
7. la construcción de $H$ y \(g\);
8. la contribución de cada factor;
9. el rango con y sin prior;
10. un orden de eliminación favorable;
11. un orden desfavorable;
12. la relación con GTSAM, g2o y Ceres;
13. el resumen final.

La demostración contiene:


```text
66 estados
```

---

#### Validación del pose graph

```python
def validar_grafo(graph):
    """Valida la estructura del pose graph y sus factores."""

    poses = [
        nodo
        for nodo, datos in graph.nodes(data=True)
        if datos.get("node_type") == "pose"
    ]

    if sorted(poses) != sorted(ORDEN_VARIABLES):
        raise ValueError("El conjunto de poses no coincide con el esperado.")
    if not nx.is_connected(graph):
        raise ValueError("El grafo completo debe ser conectado.")
    if graph.degree["prior_x0"] != 1:
        raise ValueError("El factor prior debe ser unario.")

    nombres_factores = {
        datos.get("factor_name")
        for _, _, datos in graph.edges(data=True)
    }
    if nombres_factores != set(ORDEN_FACTORES):
        raise ValueError("Los factores del grafo no coinciden con el orden esperado.")

    for factor_name in ORDEN_FACTORES:
        factor = obtener_factor(graph, factor_name)
        informacion = factor["information"]
        covarianza = factor["covariance"]

        if not np.allclose(
            covarianza @ informacion,
            np.eye(3),
            atol=1e-9,
        ):
            raise ValueError(f"Covarianza e información inconsistentes en {factor_name}.")
```

La validación comprueba:

- que existan exactamente las seis poses previstas;
- que el grafo completo sea conectado;
- que el prior tenga grado uno;
- que estén presentes los ocho factores;
- que cada covarianza e información sean coherentes;
- que se cumpla aproximadamente:

$$
\Sigma_k\Omega_k=I
$$

---

#### Validación de la estructura dispersa

```python
def validar_estructura_dispersa(graph, sistema, analysis):
    """Comprueba dimensiones, patrones, simetría, rango y fill-in."""

    j = sistema["jacobian"]
    h = sistema["hessian"]
    omega = sistema["information"]
    e = sistema["residuals"]
    g = sistema["gradient"]

    if j.shape != (24, 18):
        raise ValueError("El jacobiano debe tener forma 24x18.")
    if h.shape != (18, 18):
        raise ValueError("La Hessiana debe tener forma 18x18.")
    if omega.shape != (24, 24):
        raise ValueError("La información global debe tener forma 24x24.")
    if e.shape != (24,) or g.shape != (18,):
        raise ValueError("Las dimensiones de e o g no son correctas.")

    if not np.allclose(h.toarray(), h.toarray().T, atol=1e-9):
        raise ValueError("La Hessiana debe ser simétrica.")

    h_recalculada = j.T @ omega @ j
    g_recalculado = np.asarray(j.T @ (omega @ e)).reshape(-1)

    if not np.allclose(h.toarray(), h_recalculada.toarray(), atol=1e-9):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(g, g_recalculado, atol=1e-9):
        raise ValueError("g no coincide con JᵀΩe.")

    estimaciones = obtener_estimaciones(graph)
    jacobiano_global = construir_jacobiano_global_numerico(
        graph,
        estimaciones,
        incluir_prior=True,
    )

    if not np.allclose(j.toarray(), jacobiano_global, atol=3e-6, rtol=3e-6):
        raise ValueError("El jacobiano ensamblado no coincide con el global numérico.")

    patron_bloques = analysis["jacobian_block_pattern"]
    for fila, factor_name in enumerate(ORDEN_FACTORES):
        variables = set(sistema["dependencies"][factor_name])
        for columna, variable in enumerate(ORDEN_VARIABLES):
            esperado = variable in variables
            if bool(patron_bloques[fila, columna]) != esperado:
                raise ValueError("El patrón por bloques no refleja las dependencias.")

    if analysis["gauge"]["without_prior"]["nullity"] != 3:
        raise ValueError("Sin prior deben existir tres grados de gauge en SE(2).")
    if analysis["gauge"]["with_prior"]["nullity"] != 0:
        raise ValueError("El prior debe eliminar la nulidad global.")

    if analysis["good_elimination"]["fill_count"] >= analysis["bad_elimination"]["fill_count"]:
        raise ValueError("El orden bueno debe producir menos fill-in que el malo.")

    if not (0.0 < analysis["jacobian_metrics"]["density"] < 1.0):
        raise ValueError("La densidad del jacobiano debe estar entre cero y uno.")
    if not (0.0 < analysis["hessian_metrics"]["density"] < 1.0):
        raise ValueError("La densidad de la Hessiana debe estar entre cero y uno.")
```

Se comprueba:

```text
J:
24 × 18

H:
18 × 18

Omega:
24 × 24

e:
24 componentes

g:
18 componentes
```

También se valida:

$$
H=H^T
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

El jacobiano ensamblado debe coincidir con el jacobiano global numérico.

El patrón por bloques debe reproducir exactamente las dependencias de los factores.

Además:

```text
nulidad sin prior = 3

nulidad con prior = 0

fill-in favorable < fill-in desfavorable
```

---

#### Validación completa

```python
def validar_resultados(graph, sistema, analysis, states):
    """Ejecuta todas las validaciones matemáticas y didácticas."""

    validar_grafo(graph)
    validar_estructura_dispersa(graph, sistema, analysis)

    if not np.isfinite(sistema["cost"]) or sistema["cost"] < 0.0:
        raise ValueError("El coste debe ser finito y no negativo.")
    if not np.all(np.isfinite(sistema["gradient"])):
        raise ValueError("El gradiente debe contener valores finitos.")
    if len(states) < 60:
        raise ValueError("La demostración debe contener al menos sesenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1].get("show_jacobian"):
        raise ValueError("La imagen final debe mostrar el jacobiano.")
    if not states[-1].get("show_hessian"):
        raise ValueError("La imagen final debe mostrar la Hessiana.")
    if not states[-1].get("show_connections"):
        raise ValueError("La imagen final debe mostrar las conexiones.")

    return {
        "factor_count": len(ORDEN_FACTORES),
        "pose_count": len(ORDEN_VARIABLES),
        "state_count": len(states),
        "cost": float(sistema["cost"]),
        "jacobian_nnz": int(analysis["jacobian_metrics"]["nnz"]),
        "hessian_nnz": int(analysis["hessian_metrics"]["nnz"]),
        "good_fill": int(analysis["good_elimination"]["fill_count"]),
        "bad_fill": int(analysis["bad_elimination"]["fill_count"]),
    }
```

La validación final exige:

- coste finito y no negativo;
- gradiente finito;
- al menos sesenta estados;
- presencia del jacobiano en el resultado final;
- presencia de la Hessiana;
- presencia de las conexiones con bibliotecas de optimización.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Poses | `6` |
| Factores | `8` |
| Estados | `66` |
| Coste | `3.066927058` |
| $\operatorname{nnz}(J)$ | `87` |
| $\operatorname{nnz}(H)$ | `152` |
| Fill-in favorable | `2` |
| Fill-in desfavorable | `6` |
| Densidad de $J$ | `20.14%` |
| Densidad de $H$ | `46.91%` |
| Rango sin prior | `15` |
| Nulidad sin prior | `3` |
| Rango con prior | `18` |
| Nulidad con prior | `0` |

La idea central del código es:

```text
cada factor depende de pocas poses

cada dependencia crea un bloque no nulo

los bloques locales se ensamblan
en una matriz global dispersa

la Hessiana conserva la conectividad
del pose graph

el orden de eliminación determina
cuánto fill-in aparece
```

---

### 5.7.46. Resultado visual

![Jacobianos y estructura dispersa en SLAM](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/07_matriz_dispersa_slam.png)

La imagen final presenta tres zonas relacionadas.

#### Panel izquierdo: métricas del sistema

Resume:

```text
6 poses

8 factores

dimensión del estado = 18

dimensión del residuo = 24

nnz(J) = 87

densidad de J = 20.1 %

nnz(H) = 152

densidad de H = 46.9 %
```

También muestra que:

```text
sin prior:
rango 15
nulidad 3

con prior:
rango 18
nulidad 0
```

#### Panel central: pose graph

El grafo contiene:

- poses azules;
- `x0` resaltada por el prior;
- odometría en verde;
- cierres de ciclo discontinuos;
- orientaciones de las poses;
- etiquetas de los factores.

La cadena de odometría produce dependencias próximas entre poses consecutivas.

Los cierres `loop_50` y `loop_14` conectan poses alejadas y añaden bloques fuera de la banda principal.

#### Panel derecho superior: jacobiano global

Las filas están agrupadas por factores y las columnas por poses.

El prior ocupa únicamente las columnas de `x0`.

Cada restricción binaria ocupa dos grupos de columnas.

Las grandes zonas blancas son ceros estructurales: esos factores no dependen de esas poses.

#### Panel derecho inferior: Hessiana aproximada

La matriz:

$$
H=J^T\Omega J
$$

es simétrica.

Los bloques diagonales reúnen información de cada pose.

Los bloques fuera de la diagonal representan acoplamientos entre poses conectadas.

La imagen permite observar directamente:

```text
arista en el pose graph
↔
bloques no nulos en J
↔
bloques simétricos en H
```

La comparación visual refuerza que el sistema puede ser grande sin ser denso.

---

### 5.7.47. Vídeo o demostración visual

[07_matriz_dispersa_slam.webm](https://github.com/user-attachments/assets/f4cf58f1-9215-431c-9b4b-ff81b4d307b7)

El vídeo recoge toda la demostración desde la creación de las poses hasta la comparación de órdenes de eliminación.

La secuencia comienza mostrando la idea:

```text
cada factor depende
de unas pocas variables
```

Después aparecen progresivamente:

```text
x0
x1
x2
x3
x4
x5
```

Al añadir el prior sobre `x0`, la animación resalta:

```text
una fila de factor

un único bloque no nulo
en las columnas de x0
```

Después se incorporan las restricciones de odometría.

Para cada arista:

```text
xi ─ xj
```

se resaltan dos bloques:

$$
\frac{\partial e_{ij}}{\partial x_i}
$$

y:

$$
\frac{\partial e_{ij}}{\partial x_j}
$$

La matriz se completa factor a factor:

```text
odom_01
odom_12
odom_23
odom_34
odom_45
```

A continuación aparecen los cierres de ciclo:

```text
loop_50:
x5 ─ x0

loop_14:
x1 ─ x4
```

Estos factores añaden bloques en columnas alejadas.

La animación termina de construir:

$$
J\in\mathbb{R}^{24\times18}
$$

con:

```text
87 elementos no nulos

densidad del 20.1 %
```

Después se muestra la transición:

$$
J
\longrightarrow
H=J^T\Omega J
$$

Cada factor aporta bloques locales:

$$
A^T\Omega A
$$

$$
A^T\Omega B
$$

$$
B^T\Omega A
$$

$$
B^T\Omega B
$$

La animación resalta la simetría:

$$
H_{ji}=H_{ij}^T
$$

y las métricas:

```text
H:
18 × 18

152 elementos no nulos

densidad del 46.9 %
```

La siguiente fase compara el sistema sin prior y con prior:

```text
sin prior:
rango 15
nulidad 3

con prior:
rango 18
nulidad 0
```

Después se simula la eliminación simbólica.

Con el orden favorable:

```text
x0 → x2 → x3 → x1 → x4 → x5
fill-in = 2
```

se crean pocas conexiones nuevas.

Con el orden desfavorable:

```text
x1 → x4 → x0 → x2 → x3 → x5
fill-in = 6
```

la matriz se densifica más durante la eliminación.

El vídeo finaliza conectando la demostración con:

```text
GTSAM

g2o

Ceres

SLAM a gran escala
```

La idea final es:

```text
la topología del grafo
determina la estructura de J

la estructura de J
determina la estructura de H

la dispersión reduce memoria y cálculo

un buen orden de eliminación
reduce el fill-in
```

---

### 5.7.48. Resumen rápido

- El jacobiano mide cómo cambian los residuos.
- Cada fila corresponde a componentes de un factor.
- Cada columna corresponde a componentes de variables.
- Una restricción local depende de pocas variables.
- Una arista pose-pose genera dos bloques no nulos.
- Un prior genera un único bloque.
- Una observación pose-landmark genera dos bloques.
- Los demás bloques son ceros estructurales.
- El patrón de dispersión refleja el factor graph.
- Una cadena produce una estructura próxima a la diagonal.
- Un cierre de ciclo añade conexiones de largo alcance.
- El jacobiano global se obtiene apilando jacobianos locales.
- La información suele ser bloque diagonal por factores.
- Gauss-Newton construye \(H=J^T\Omega J\).
- El gradiente aproximado es \(g=J^T\Omega e\).
- Cada factor aporta pequeños bloques a \(H\) y \(g\).
- Los bloques diagonales acumulan información local.
- Los bloques fuera de la diagonal representan acoplamientos.
- La Hessiana aproximada es simétrica.
- El sistema normal puede resolverse de forma dispersa.
- No debe calcularse una inversa explícita.
- Cholesky dispersa aprovecha la estructura.
- La factorización puede introducir *fill-in*.
- El orden de eliminación influye en el *fill-in*.
- Eliminar una variable conecta a sus vecinos.
- Los buenos ordenamientos reducen memoria y operaciones.
- El complemento de Schur elimina landmarks eficientemente.
- Los landmarks suelen formar un bloque fácil de resolver.
- Una representación densa almacena muchos ceros innecesarios.
- Una representación dispersa guarda valores e índices.
- COO es cómodo para ensamblar.
- CSR agrupa por filas.
- CSC agrupa por columnas.
- Los bloques permiten respetar las dimensiones geométricas.
- Las poses 2D suelen producir bloques \(3\times3\).
- Las poses 3D suelen utilizar incrementos de seis componentes.
- Los jacobianos pueden ser analíticos, numéricos o automáticos.
- Los jacobianos analíticos deben validarse.
- Los ceros numéricos no deben confundirse con ceros estructurales.
- La dispersión permite abordar SLAM a gran escala.
- La conectividad del grafo determina la conectividad de la Hessiana.
- El prior evita singularidades de gauge.
- La estructura dispersa se mantiene entre iteraciones.
- Los valores cambian, pero muchas posiciones siguen siendo cero.
- La optimización incremental reutiliza estructura e información.
- GTSAM trabaja con factores y eliminación.
- g2o está orientado a optimización de grafos dispersos.
- Ceres permite construir problemas de mínimos cuadrados por bloques.
- El grafo y la matriz son dos vistas del mismo problema.
- La eficiencia surge de explotar la localidad.

---

### 5.7.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | La conectividad de factores determina los bloques no nulos |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Cada residuo aporta filas al jacobiano |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | El sistema disperso procede del coste global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Las matrices de información ponderan los bloques |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | El prior añade un bloque local y elimina el gauge |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Cada iteración reconstruye o actualiza el sistema lineal |
| Gauss-Newton | Utiliza \(H=J^T\Omega J\) |
| Levenberg-Marquardt | Añade amortiguación a una Hessiana dispersa |
| Pose Graph SLAM | Produce bloques pose-pose |
| Landmark SLAM | Produce bloques pose-landmark |
| Bundle Adjustment | Utiliza el complemento de Schur |
| Cierres de ciclo | Añaden bloques alejados de la diagonal |
| Optimización incremental | Reutiliza factorizaciones y estructura |
| SLAM a gran escala | Depende del almacenamiento y resolución dispersos |
| GTSAM | Relaciona factores, eliminación y sistemas dispersos |
| g2o | Organiza vértices, aristas y bloques de optimización |
| Ceres Solver | Construye mínimos cuadrados no lineales mediante bloques residuales |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam) | Combina grafo, jacobianos, Hessiana y resolución dispersa |

---

### 5.7.50. Siguiente lectura recomendada

Después de comprender los jacobianos y la dispersión, la continuidad natural es:

```text
factor local
→ jacobianos locales
→ ensamblaje global
→ Hessiana dispersa
→ orden de eliminación
→ factorización
→ actualización
```

Las siguientes lecturas recomendadas son:

1. **Gauss-Newton por bloques**  
   Para construir \(H\) y \(g\) directamente desde cada factor.

2. **Factorización de Cholesky dispersa**  
   Para resolver sistemas simétricos sin almacenar ceros.

3. **Ordenamiento y fill-in**  
   Para comprender por qué el mismo problema puede tener costes de resolución muy diferentes.

4. **Complemento de Schur**  
   Para eliminar landmarks en Bundle Adjustment y Landmark SLAM.

5. **Optimización incremental**  
   Para actualizar solo las partes afectadas cuando llegan nuevas mediciones.

6. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam)  
   Para integrar residuos, jacobianos, información, priors y resolución dispersa.

> **Idea de continuidad:**  
> Cada factor aporta una pequeña pieza del sistema. La suma de todas esas piezas crea una matriz global grande, pero muy dispersa. Explotar esa estructura es lo que convierte la optimización de grafos en una herramienta viable para SLAM a gran escala.

---

<a id="6-graph-slam-y-slam-basado-en-grafos"></a>

# 6. Graph SLAM y SLAM basado en grafos

SLAM es el problema de construir una representación del entorno mientras se estima simultáneamente el movimiento del robot dentro de ese entorno.

Las dos preguntas principales son:

```text
¿Dónde está el robot?

¿Cómo es el entorno que lo rodea?
```

Estas preguntas están acopladas.

Para construir un mapa correcto, el robot necesita conocer desde qué poses tomó sus mediciones.

Para estimar sus poses con precisión, necesita comparar las mediciones actuales con un mapa o con observaciones anteriores.

```text
localización
depende del mapa

mapeado
depende de la localización
```

Graph SLAM representa este problema mediante un grafo:

```text
vértices:
variables desconocidas

aristas o factores:
mediciones y restricciones
```

Las variables pueden incluir:

- poses del robot;
- landmarks;
- velocidades;
- sesgos de sensores;
- parámetros de calibración;
- poses de cámaras;
- posiciones de objetos.

Las restricciones pueden proceder de:

- odometría;
- cámaras;
- LiDAR;
- IMU;
- GNSS;
- landmarks conocidos;
- cierres de ciclo;
- priors.

El objetivo general es encontrar la configuración del grafo que explica mejor todas las mediciones.

$$
X^*
=
\arg\min_X
\sum_k
e_k(X)^T
\Omega_k
e_k(X)
$$

donde:

- $X$ contiene las variables optimizadas;
- $e_k(X)$ es el residuo del factor $k$;
- $\Omega_k$ pondera el residuo según la confianza en la medición.

```mermaid
flowchart LR
    A["Sensores"]
    B["Front-end"]
    C["Asociaciones y restricciones"]
    D["Grafo de factores"]
    E["Back-end"]
    F["Trayectoria optimizada"]
    G["Mapa"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    E --> G

    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

En este capítulo se conectan las ideas anteriores:

```text
variables
+
mediciones
+
residuos
+
incertidumbre
+
priors
+
optimización no lineal
+
matrices dispersas
=
Graph SLAM
```

---

<a id="6-1-introduccion-a-slam"></a>

## 6.1. Introducción a SLAM

SLAM significa:

```text
Simultaneous Localization and Mapping

Localización y mapeado simultáneos
```

Un robot móvil entra en un entorno desconocido y recibe mediciones de sus sensores.

A partir de ellas intenta estimar:

1. su trayectoria;
2. la geometría del entorno;
3. la relación entre observaciones tomadas en instantes diferentes;
4. la incertidumbre de sus estimaciones.

El problema aparece porque ningún sensor es perfecto.

La odometría acumula error.

Las cámaras pueden perder características.

El LiDAR puede producir asociaciones ambiguas.

La IMU deriva al integrar aceleraciones y velocidades angulares.

Una medición aislada no suele ser suficiente para determinar una pose global exacta.

Por ello, SLAM combina información a lo largo del tiempo.

```text
mediciones locales ruidosas
+
relaciones temporales
+
observaciones repetidas
=
estimación global coherente
```

---

### 6.1.1. Idea central

El robot quiere construir un mapa mientras estima dónde está.

Estas dos tareas se resuelven conjuntamente:

$$
\text{trayectoria}
+
\text{mapa}
$$

La estimación se corrige continuamente al recibir nuevas mediciones.

Una observación actual puede modificar:

- la pose actual;
- poses anteriores;
- la posición de landmarks;
- la forma global del mapa.

---

### 6.1.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir el problema SLAM;
2. distinguir localización, mapeado y SLAM;
3. explicar por qué ambas tareas están acopladas;
4. interpretar una trayectoria real;
5. interpretar una trayectoria estimada;
6. explicar qué es la odometría;
7. comprender el error incremental;
8. comprender la deriva acumulada;
9. distinguir error local y error global;
10. interpretar una pose 2D;
11. interpretar una pose 3D;
12. reconocer el papel de los sensores;
13. distinguir sensores propioceptivos y exteroceptivos;
14. explicar qué aporta la odometría de ruedas;
15. explicar qué aporta una IMU;
16. explicar qué aporta una cámara;
17. explicar qué aporta un LiDAR;
18. explicar qué aporta GNSS;
19. definir un landmark;
20. distinguir mapas métricos y topológicos;
21. distinguir SLAM online y SLAM de trayectoria completa;
22. distinguir front-end y back-end;
23. explicar la asociación de datos;
24. definir un cierre de ciclo;
25. comprender cómo un cierre corrige la deriva;
26. reconocer falsos cierres de ciclo;
27. explicar el papel de los priors;
28. reconocer la libertad de gauge;
29. interpretar una distribución probabilística;
30. formular SLAM como estimación MAP;
31. distinguir modelo de movimiento y modelo de observación;
32. comprender la predicción;
33. comprender la corrección;
34. distinguir filtros y suavizado;
35. reconocer EKF-SLAM;
36. reconocer FastSLAM;
37. reconocer Graph SLAM;
38. interpretar un pose graph;
39. interpretar un factor graph;
40. comprender la optimización global;
41. reconocer la no linealidad;
42. comprender la importancia de la inicialización;
43. interpretar la consistencia del mapa;
44. distinguir precisión y exactitud;
45. reconocer fuentes de degeneración;
46. interpretar un experimento de deriva;
47. conectar SLAM con ORB-SLAM3;
48. conectar SLAM con OpenCV;
49. conectar SLAM con ROS 2 y Gazebo;
50. relacionar la teoría con un TFG de robótica.

---

### 6.1.3. Localización

En localización se supone que el mapa ya es conocido.

El robot busca su pose:

$$
x_t
$$

a partir de:

- el mapa;
- los controles anteriores;
- las mediciones actuales;
- la estimación previa.

Conceptualmente:

$$
p(x_t\mid z_{1:t},u_{1:t},m)
$$

donde:

- $z_{1:t}$ son las mediciones;
- $u_{1:t}$ son los controles o incrementos de movimiento;
- $m$ es el mapa conocido.

---

### 6.1.4. Mapeado

En mapeado se supone que la trayectoria del robot es conocida.

El objetivo es estimar el mapa:

$$
m
$$

a partir de:

- las poses desde las que se observó;
- las mediciones tomadas en esas poses.

Conceptualmente:

$$
p(m\mid x_{0:t},z_{1:t})
$$

Si las poses contienen error, el mapa también se deformará.

---

### 6.1.5. SLAM

En SLAM ni la trayectoria ni el mapa son completamente conocidos.

Se estima conjuntamente:

$$
p(x_{0:t},m\mid z_{1:t},u_{1:t})
$$

El robot utiliza sus propias estimaciones para interpretar las nuevas mediciones.

Por eso el problema contiene realimentación.

```text
la pose ayuda a interpretar la observación

la observación ayuda a corregir la pose
```

---

### 6.1.6. El problema del huevo y la gallina

Para situar una pared en el mapa se necesita conocer la pose del sensor.

Para corregir la pose mediante la pared se necesita conocer dónde está la pared.

Esta dependencia circular es el núcleo del problema SLAM.

No se resuelve separando completamente ambas tareas, sino manteniendo una estimación conjunta y actualizándola con cada nueva fuente de información.

---

### 6.1.7. Pose del robot en 2D

Una pose plana puede representarse como:

$$
x_t
=
\begin{bmatrix}
p_{x,t}\\
p_{y,t}\\
\theta_t
\end{bmatrix}
$$

Incluye:

- posición horizontal;
- posición vertical;
- orientación.

No debe confundirse con un punto.

Dos robots pueden ocupar la misma posición y tener orientaciones diferentes.

---

### 6.1.8. Pose del robot en 3D

Una pose tridimensional contiene:

- tres componentes de traslación;
- tres grados de libertad de rotación.

Puede representarse mediante una transformación:

$$
T_t
\in
SE(3)
$$

con:

$$
T_t
=
\begin{bmatrix}
R_t&t_t\\
0&1
\end{bmatrix}
$$

donde:

- $R_t\in SO(3)$ es la rotación;
- $t_t\in\mathbb{R}^3$ es la traslación.

---

### 6.1.9. Trayectoria

La trayectoria completa es:

$$
X_{0:T}
=
\left\{
x_0,x_1,\ldots,x_T
\right\}
$$

Cada pose corresponde a un instante, fotograma, escaneo o estado seleccionado.

En Graph SLAM no siempre se crea un nodo en cada instante físico.

Pueden utilizarse:

- fotogramas clave;
- escaneos seleccionados;
- poses separadas por una distancia;
- poses asociadas a eventos relevantes.

---

### 6.1.10. Trayectoria real y trayectoria estimada

La trayectoria real es el movimiento que realmente realizó el robot.

La trayectoria estimada es la reconstrucción calculada a partir de sensores.

Se pueden escribir como:

$$
X^{\mathrm{real}}
=
\left\{
x_0^{\mathrm{real}},
\ldots,
x_T^{\mathrm{real}}
\right\}
$$

$$
\hat X
=
\left\{
\hat x_0,
\ldots,
\hat x_T
\right\}
$$

El objetivo es que:

$$
\hat x_t
\approx
x_t^{\mathrm{real}}
$$

---

### 6.1.11. Ground truth

El *ground truth* es una referencia externa utilizada para evaluar la estimación.

Puede obtenerse mediante:

- sistemas de captura de movimiento;
- GNSS de alta precisión;
- estaciones totales;
- marcadores calibrados;
- simuladores;
- trayectorias de referencia.

No suele formar parte del algoritmo SLAM durante una ejecución normal.

Se utiliza para medir el error.

---

### 6.1.12. Odometría

La odometría estima el movimiento incremental del robot.

Entre dos instantes:

$$
u_t
\approx
x_{t-1}^{-1}\oplus x_t
$$

Puede proceder de:

- encoders;
- integración de IMU;
- odometría visual;
- odometría LiDAR;
- fusión de varios sensores.

La odometría normalmente proporciona movimiento relativo, no una pose global absoluta.

---

### 6.1.13. Integración de incrementos

Si se conoce una pose inicial:

$$
\hat x_0
$$

la siguiente pose puede predecirse como:

$$
\hat x_t
=
\hat x_{t-1}
\oplus
\tilde u_t
$$

donde:

$$
\tilde u_t
$$

es el incremento medido.

Repitiendo el proceso:

$$
\hat x_T
=
\hat x_0
\oplus
\tilde u_1
\oplus
\tilde u_2
\oplus
\cdots
\oplus
\tilde u_T
$$

---

### 6.1.14. Ruido de odometría

Una medición real puede modelarse como:

$$
\tilde u_t
=
u_t
\oplus
n_t
$$

donde:

- $u_t$ es el movimiento verdadero;
- $n_t$ es el error.

El ruido puede afectar a:

- distancia recorrida;
- desplazamiento lateral;
- giro;
- escala;
- sincronización;
- deslizamiento.

---

### 6.1.15. Error incremental

El error de un incremento puede ser pequeño:

$$
e_t
=
u_t^{-1}
\oplus
\tilde u_t
$$

Sin embargo, la trayectoria integra muchos incrementos.

Los errores sucesivos se componen y afectan a todas las poses posteriores.

Un error angular pequeño puede producir un error de posición grande después de recorrer suficiente distancia.

---

### 6.1.16. Deriva

La deriva es el crecimiento progresivo del error de la trayectoria estimada.

```text
paso 1:
error pequeño

paso 20:
errores acumulados

paso 100:
trayectoria desplazada y girada
```

La odometría puede conservar razonablemente el movimiento local y, al mismo tiempo, producir una posición global muy incorrecta.

---

### 6.1.17. Deriva traslacional

La deriva traslacional afecta a la posición:

$$
e_{p,t}
=
\left\|
\hat p_t-p_t^{\mathrm{real}}
\right\|_2
$$

Puede crecer por:

- error de escala;
- deslizamiento;
- ruido de distancia;
- errores de integración;
- deformación de la trayectoria.

---

### 6.1.18. Deriva angular

La deriva angular puede expresarse como:

$$
e_{\theta,t}
=
\operatorname{wrap}
\left(
\hat\theta_t-\theta_t^{\mathrm{real}}
\right)
$$

Aunque:

$$
|e_{\theta,t}|
$$

sea pequeño, la dirección incorrecta modifica todos los desplazamientos posteriores.

---

### 6.1.19. Error acumulado

Una medida sencilla es:

$$
E_t
=
\left\|
\hat p_t-p_t^{\mathrm{real}}
\right\|_2
$$

También puede utilizarse una combinación de traslación y rotación:

$$
E_t^2
=
e_{p,t}^T
W_p
e_{p,t}
+
w_\theta e_{\theta,t}^2
$$

La elección de pesos depende de las unidades y del objetivo de evaluación.

---

### 6.1.20. Error local y error global

#### Error local

Compara incrementos cercanos:

$$
u_t^{\mathrm{real}}
$$

y:

$$
\tilde u_t
$$

#### Error global

Compara poses integradas:

$$
x_t^{\mathrm{real}}
$$

y:

$$
\hat x_t
$$

Un sistema puede tener errores locales pequeños y aun así presentar una deriva global importante.

---

### 6.1.21. Por qué una trayectoria cerrada no se cierra

Supongamos que el robot vuelve físicamente al inicio:

$$
x_T^{\mathrm{real}}
\approx
x_0^{\mathrm{real}}
$$

La odometría integrada puede producir:

$$
\hat x_T
\neq
\hat x_0
$$

La separación entre ambos extremos representa la deriva acumulada.

```text
mundo real:
el robot vuelve al origen

odometría:
la trayectoria termina lejos
```

---

### 6.1.22. Sensores propioceptivos

Los sensores propioceptivos miden el estado interno o el movimiento del robot.

Ejemplos:

- encoders;
- IMU;
- velocidad de motores;
- dirección;
- articulaciones;
- sensores inerciales.

Suelen proporcionar información de alta frecuencia, pero acumulan error al integrarse.

---

### 6.1.23. Sensores exteroceptivos

Los sensores exteroceptivos observan el entorno.

Ejemplos:

- cámaras;
- LiDAR;
- radar;
- sonar;
- sensores de profundidad;
- GNSS;
- balizas externas.

Permiten relacionar la pose actual con elementos del mundo.

---

### 6.1.24. Encoders y odometría de ruedas

Los encoders miden el giro de las ruedas.

En un robot diferencial pueden estimarse:

- desplazamiento lineal;
- giro;
- velocidad.

Sus errores incluyen:

- radio de rueda mal calibrado;
- distancia entre ruedas incorrecta;
- deslizamiento;
- suelo irregular;
- cuantización.

---

### 6.1.25. IMU

Una IMU puede medir:

- aceleración lineal;
- velocidad angular;
- campo magnético, si incluye magnetómetro.

La integración de sus medidas permite predecir movimiento, pero aparecen:

- sesgos;
- ruido;
- deriva;
- errores de gravedad;
- errores de orientación.

En SLAM visual-inercial, la IMU ayuda especialmente durante movimientos rápidos o imágenes poco informativas.

---

### 6.1.26. Cámaras

Una cámara proporciona imágenes del entorno.

El sistema puede detectar y seguir:

- esquinas;
- puntos;
- líneas;
- planos;
- descriptores;
- objetos.

La geometría multivista permite estimar movimiento y estructura.

Las cámaras pueden ser:

- monoculares;
- estéreo;
- RGB-D;
- omnidireccionales.

---

### 6.1.27. LiDAR

Un LiDAR mide distancias a superficies.

Puede producir:

- escaneos 2D;
- nubes de puntos 3D;
- perfiles de profundidad.

El movimiento puede estimarse alineando escaneos consecutivos o comparándolos con un mapa.

Sus limitaciones incluyen:

- geometrías repetitivas;
- escenas con pocas estructuras;
- objetos móviles;
- coste computacional;
- calibración.

---

### 6.1.28. GNSS

GNSS proporciona información de posición global cuando existe cobertura suficiente.

Puede utilizarse como:

- prior absoluto;
- factor de posición;
- referencia para limitar deriva;
- fuente de evaluación.

En interiores, túneles o zonas urbanas puede ser insuficiente o no estar disponible.

SLAM permite trabajar sin depender continuamente de una referencia global.

---

### 6.1.29. Landmarks

Un landmark es una entidad del entorno que puede observarse desde varias poses.

Puede ser:

- un punto visual;
- una esquina;
- una baliza;
- una línea;
- un plano;
- una característica geométrica;
- un objeto identificado.

Su posición puede formar parte del estado:

$$
l_j
$$

Una observación conecta:

$$
x_i
\longleftrightarrow
l_j
$$

---

### 6.1.30. Mapa de landmarks

Un mapa disperso puede representarse como:

$$
M=
\left\{
l_1,l_2,\ldots,l_N
\right\}
$$

No reconstruye necesariamente todas las superficies.

Almacena elementos útiles para:

- localización;
- seguimiento;
- cierres de ciclo;
- planificación;
- reconocimiento de lugares.

---

### 6.1.31. Mapa métrico

Un mapa métrico representa geometría con coordenadas y distancias.

Ejemplos:

- mapa de ocupación;
- nube de puntos;
- mapa de landmarks;
- malla;
- mapa de profundidad;
- mapa de vóxeles.

Permite responder preguntas como:

```text
¿a qué distancia está el obstáculo?

¿qué posición ocupa el landmark?
```

---

### 6.1.32. Mapa topológico

Un mapa topológico representa lugares y conexiones.

Ejemplo:

```text
habitación A
→ pasillo
→ habitación B
```

Puede no conservar una geometría métrica completa.

En algunos sistemas se combinan:

```text
información métrica local

estructura topológica global
```

---

### 6.1.33. Modelo de movimiento

El modelo de movimiento describe cómo evoluciona el estado:

$$
x_t
=
f(x_{t-1},u_t,w_t)
$$

donde:

- $u_t$ es el control o incremento;
- $w_t$ representa ruido de proceso.

Este modelo genera una predicción.

---

### 6.1.34. Modelo de observación

El modelo de observación relaciona el estado con una medición:

$$
z_t
=
h(x_t,m,v_t)
$$

donde:

- $m$ representa elementos del mapa;
- $v_t$ es ruido de medición.

La predicción de la observación es:

$$
\hat z_t=h(\hat x_t,\hat m)
$$

---

### 6.1.35. Residuo de observación

El residuo compara la medición y su predicción:

$$
e_t
=
z_t\ominus\hat z_t
$$

En espacios euclídeos puede escribirse como:

$$
e_t=z_t-\hat z_t
$$

Para poses y rotaciones se utilizan operaciones compatibles con su geometría.

---

### 6.1.36. Predicción y corrección

Muchos métodos de estimación alternan:

#### Predicción

```text
usar movimiento
para avanzar la estimación
```

#### Corrección

```text
usar observaciones
para reducir el error
```

En Graph SLAM, las restricciones se acumulan y se optimizan conjuntamente.

---

### 6.1.37. Asociación de datos

La asociación de datos responde:

```text
¿qué elemento actual
corresponde a qué elemento anterior?
```

Ejemplos:

- qué punto visual es el mismo landmark;
- qué escaneo corresponde a una zona ya visitada;
- qué detección pertenece a una baliza conocida.

Una asociación incorrecta puede introducir una restricción falsa.

---

### 6.1.38. Cierre de ciclo

Un cierre de ciclo aparece cuando el robot reconoce un lugar visitado anteriormente.

Se añade una relación entre poses alejadas temporalmente:

$$
x_i
\longleftrightarrow
x_j
$$

con:

$$
|i-j|\gg1
$$

Esta restricción permite corregir la deriva acumulada entre ambos instantes.

---

### 6.1.39. Efecto global de un cierre de ciclo

Antes del cierre:

```text
la trayectoria puede estar deformada

el final puede quedar lejos del inicio
```

Después del cierre:

```text
las poses se redistribuyen

el error se reparte por la trayectoria

el mapa se vuelve más coherente
```

No se corrige únicamente la última pose.

La optimización puede modificar muchas poses anteriores.

---

### 6.1.40. Falso cierre de ciclo

Un falso cierre relaciona lugares diferentes como si fueran el mismo.

Puede causar:

- deformaciones grandes;
- superposición de zonas distintas;
- trayectorias imposibles;
- corrupción global del mapa.

Por ello suelen utilizarse:

- verificación geométrica;
- puntuaciones de similitud;
- estimadores robustos;
- rechazo de outliers;
- consistencia temporal.

---

### 6.1.41. Front-end

El front-end transforma datos de sensores en restricciones.

Puede realizar:

- extracción de características;
- correspondencias;
- estimación de movimiento;
- alineamiento de escaneos;
- detección de lugares;
- asociación de datos;
- selección de keyframes.

Su salida alimenta el grafo.

---

### 6.1.42. Back-end

El back-end optimiza las variables a partir de las restricciones.

Recibe:

```text
variables iniciales

factores

mediciones

matrices de información
```

Calcula:

```text
residuos

jacobianos

sistema lineal

actualizaciones

trayectoria optimizada
```

Graph SLAM pertenece principalmente al back-end.

---

### 6.1.43. Formulación probabilística

El objetivo puede formularse como estimación de máxima probabilidad a posteriori:

$$
X^*
=
\arg\max_X
p(X\mid Z,U)
$$

Aplicando Bayes:

$$
p(X\mid Z,U)
\propto
p(Z\mid X,U)p(X\mid U)
$$

Bajo modelos gaussianos, maximizar la probabilidad conduce a minimizar una suma de errores cuadráticos ponderados.

---

### 6.1.44. De probabilidad a mínimos cuadrados

Si:

$$
e_k(X)
\sim
\mathcal{N}(0,\Sigma_k)
$$

entonces:

$$
p(z_k\mid X)
\propto
\exp
\left(
-\frac{1}{2}
e_k(X)^T
\Sigma_k^{-1}
e_k(X)
\right)
$$

Definiendo:

$$
\Omega_k=\Sigma_k^{-1}
$$

la estimación MAP se convierte en:

$$
X^*
=
\arg\min_X
\sum_k
e_k(X)^T
\Omega_k
e_k(X)
$$

---

### 6.1.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `01_slam_deriva_odometria.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/01_slam_deriva_odometria.py)

El programa simula el problema que motiva la aparición de SLAM:

```text
el robot recorre una trayectoria real cerrada

la odometría mide pequeños movimientos relativos

cada medición contiene un error pequeño

los incrementos se integran uno tras otro

el error global aumenta progresivamente

la trayectoria estimada deja de cerrar
```

El ejemplo crea:

```text
97 poses

96 incrementos reales

96 mediciones de odometría

97 poses estimadas

un grafo de odometría con 97 nodos y 96 aristas
```

La cadena inicial es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x95 ─ x96
```

Todavía no contiene cierres de ciclo. Por tanto, representa la estimación inicial disponible antes de introducir Graph SLAM.

Los parámetros deterministas del ejemplo son:

```python
# ---------------------------------------------------------------------------

NUMERO_INCREMENTOS = 96

AMPLITUD_X_PRINCIPAL = 4.40
AMPLITUD_X_SECUNDARIA = 0.55
AMPLITUD_Y_PRINCIPAL = 3.20
AMPLITUD_Y_SECUNDARIA = 0.35

SESGO_ESCALA_BASE = 1.007
AMPLITUD_ESCALA = 0.003
SESGO_LATERAL = 0.0015
AMPLITUD_LATERAL = 0.0018
SESGO_ANGULAR_GRADOS = 0.140
AMPLITUD_ANGULAR_GRADOS = 0.025
AMPLITUD_ANGULAR_SECUNDARIA_GRADOS = 0.012

TOLERANCIA_CIERRE_REAL = 1e-9
TOLERANCIA_REINTEGRACION = 1e-10


```

El ruido combina:

```text
sesgo de escala

oscilación de escala

error longitudinal

sesgo lateral

oscilación lateral

sesgo angular

oscilaciones angulares
```

No se utilizan números aleatorios. Todas las ejecuciones producen exactamente la misma trayectoria y las mismas métricas.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)

    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")

    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función lleva cualquier ángulo al intervalo:

$$
[-\pi,\pi)
$$

Esto permite comparar orientaciones equivalentes sin introducir saltos de $2\pi$.

---

#### Validación de una pose

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose plana (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener exactamente tres componentes.")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = pose.copy()
    resultado[2] = normalizar_angulo(resultado[2])
    return resultado
```

Cada pose plana se representa como:

$$
x=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

La función comprueba:

- que existan exactamente tres componentes;
- que todos los valores sean finitos;
- que la orientación quede normalizada.

---

#### Validación de una trayectoria

```python
def validar_trayectoria(trayectoria, nombre="trayectoria"):
    """Valida una secuencia de poses con forma (N, 3)."""

    trayectoria = np.asarray(trayectoria, dtype=float)

    if trayectoria.ndim != 2 or trayectoria.shape[1] != 3:
        raise ValueError(f"{nombre} debe tener forma (N, 3).")
    if trayectoria.shape[0] < 2:
        raise ValueError(f"{nombre} debe contener al menos dos poses.")
    if not np.all(np.isfinite(trayectoria)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    resultado = trayectoria.copy()
    resultado[:, 2] = np.array(
        [normalizar_angulo(angulo) for angulo in resultado[:, 2]],
        dtype=float,
    )
    return resultado
```

Una trayectoria debe tener forma:

$$
X\in\mathbb{R}^{N\times3}
$$

Cada fila contiene una pose.

La función exige al menos dos poses y normaliza todas las orientaciones.

Aunque también se utiliza para validar incrementos, cada incremento mantiene la misma estructura:

$$
u_t=
\begin{bmatrix}
\Delta x_t\\
\Delta y_t\\
\Delta\theta_t
\end{bmatrix}
$$

---

#### Conversión de una pose a una matriz de $SE(2)$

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

La pose se transforma en:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

Esta representación permite componer movimientos mediante productos matriciales.

---

#### Conversión de una matriz de $SE(2)$ a pose

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea válida en una pose plana."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La matriz de SE(2) debe tener forma 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La matriz de SE(2) debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila no corresponde a una matriz homogénea.")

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

La función recupera:

```text
posición x

posición y

orientación
```

La orientación se calcula mediante:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

También se comprueba que la última fila de la matriz homogénea sea:

$$
\begin{bmatrix}
0&0&1
\end{bmatrix}
$$

---

#### Composición de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula la composición pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

La composición:

$$
x_a\oplus x_b
$$

se calcula como:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

Esta es la operación utilizada para integrar la odometría.

---

#### Inversión de una pose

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

Para:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

se utiliza:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

La inversión permite expresar una pose respecto al sistema de referencia de otra.

---

#### Movimiento relativo entre dos poses

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula el incremento local pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

El incremento real entre dos poses consecutivas es:

$$
u_t
=
x_{t-1}^{-1}\oplus x_t
$$

El resultado está expresado en el sistema de referencia local de la pose anterior.

---

#### Creación de la trayectoria real

```python
def crear_trayectoria_real(numero_incrementos=NUMERO_INCREMENTOS):
    """Crea una trayectoria cerrada, suave y determinista."""

    numero_incrementos = int(numero_incrementos)

    if numero_incrementos < 24:
        raise ValueError("Se necesitan al menos 24 incrementos.")

    parametro = np.linspace(
        0.0,
        2.0 * np.pi,
        numero_incrementos + 1,
        dtype=float,
    )

    x = (
        AMPLITUD_X_PRINCIPAL * np.cos(parametro)
        + AMPLITUD_X_SECUNDARIA * np.cos(2.0 * parametro)
    )
    y = (
        AMPLITUD_Y_PRINCIPAL * np.sin(parametro)
        + AMPLITUD_Y_SECUNDARIA * np.sin(3.0 * parametro)
    )

    derivada_x = (
        -AMPLITUD_X_PRINCIPAL * np.sin(parametro)
        - 2.0 * AMPLITUD_X_SECUNDARIA * np.sin(2.0 * parametro)
    )
    derivada_y = (
        AMPLITUD_Y_PRINCIPAL * np.cos(parametro)
        + 3.0 * AMPLITUD_Y_SECUNDARIA * np.cos(3.0 * parametro)
    )
    theta = np.arctan2(derivada_y, derivada_x)

    # La primera pose define el origen del mapa.
    x = x - x[0]
    y = y - y[0]

    trayectoria = np.column_stack((x, y, theta))
    trayectoria[:, 2] = np.array(
        [normalizar_angulo(angulo) for angulo in trayectoria[:, 2]],
        dtype=float,
    )

    # El último punto coincide exactamente con el primero.
    trayectoria[-1, :2] = trayectoria[0, :2]
    trayectoria[-1, 2] = trayectoria[0, 2]

    return validar_trayectoria(trayectoria, "trayectoria real")
```

La trayectoria real se genera mediante una curva paramétrica cerrada:

$$
x(s)
=
4.40\cos(s)
+
0.55\cos(2s)
$$

$$
y(s)
=
3.20\sin(s)
+
0.35\sin(3s)
$$

con:

$$
s\in[0,2\pi]
$$

La orientación se obtiene a partir de la tangente:

$$
\theta(s)
=
\operatorname{atan2}
\left(
\frac{dy}{ds},
\frac{dx}{ds}
\right)
$$

Después se traslada toda la curva para que la primera posición sea el origen.

El último punto se iguala exactamente al primero:

$$
p_{96}^{\mathrm{real}}
=
p_0^{\mathrm{real}}
$$

y:

$$
\theta_{96}^{\mathrm{real}}
=
\theta_0^{\mathrm{real}}
$$

La trayectoria real tiene:

```text
96 incrementos

97 poses

cierre exacto
```

---

#### Creación de los incrementos reales

```python
def crear_incrementos_reales(trayectoria_real):
    """Convierte una trayectoria absoluta en incrementos relativos."""

    trayectoria_real = validar_trayectoria(
        trayectoria_real,
        "trayectoria real",
    )

    return np.array(
        [
            calcular_movimiento_relativo(
                trayectoria_real[indice - 1],
                trayectoria_real[indice],
            )
            for indice in range(1, len(trayectoria_real))
        ],
        dtype=float,
    )
```

Cada incremento se calcula mediante:

$$
u_t^{\mathrm{real}}
=
\left(
x_{t-1}^{\mathrm{real}}
\right)^{-1}
\oplus
x_t^{\mathrm{real}}
$$

La trayectoria absoluta se transforma así en una secuencia de mediciones relativas ideales.

---

#### Generación del ruido odométrico

```python
def generar_ruido_odometrico(incrementos_reales):
    """Añade escala, deriva angular y error lateral deterministas."""

    incrementos_reales = validar_trayectoria(
        incrementos_reales,
        "incrementos reales",
    )

    incrementos_medidos = []
    escalas = []
    errores_laterales = []
    errores_angulares = []
    errores_longitudinales = []

    for indice, incremento in enumerate(incrementos_reales, start=1):
        escala = (
            SESGO_ESCALA_BASE
            + AMPLITUD_ESCALA * np.sin(0.19 * indice)
        )
        error_longitudinal = 0.0010 * np.cos(0.33 * indice)
        error_lateral = (
            SESGO_LATERAL
            + AMPLITUD_LATERAL * np.sin(0.41 * indice)
        )
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + AMPLITUD_ANGULAR_GRADOS * np.sin(0.23 * indice)
            + AMPLITUD_ANGULAR_SECUNDARIA_GRADOS
            * np.cos(0.17 * indice)
        )

        incremento_medido = validar_pose(
            np.array(
                [
                    incremento[0] * escala + error_longitudinal,
                    incremento[1] + error_lateral,
                    normalizar_angulo(incremento[2] + error_angular),
                ],
                dtype=float,
            ),
            nombre=f"incremento medido {indice}",
        )

        incrementos_medidos.append(incremento_medido)
        escalas.append(escala)
        errores_laterales.append(error_lateral)
        errores_angulares.append(error_angular)
        errores_longitudinales.append(error_longitudinal)

    return {
        "measured_increments": np.asarray(incrementos_medidos, dtype=float),
        "scale_factors": np.asarray(escalas, dtype=float),
        "lateral_errors": np.asarray(errores_laterales, dtype=float),
        "angular_errors": np.asarray(errores_angulares, dtype=float),
        "longitudinal_errors": np.asarray(
            errores_longitudinales,
            dtype=float,
        ),
    }
```

Para cada incremento real:

$$
u_t^{\mathrm{real}}
=
\begin{bmatrix}
\Delta x_t\\
\Delta y_t\\
\Delta\theta_t
\end{bmatrix}
$$

se crea una medición:

$$
\tilde u_t
=
\begin{bmatrix}
s_t\Delta x_t+e_{x,t}\\
\Delta y_t+e_{y,t}\\
\Delta\theta_t+e_{\theta,t}
\end{bmatrix}
$$

El factor de escala es:

$$
s_t
=
1.007
+
0.003\sin(0.19t)
$$

El error longitudinal es:

$$
e_{x,t}
=
0.001\cos(0.33t)
$$

El error lateral es:

$$
e_{y,t}
=
0.0015
+
0.0018\sin(0.41t)
$$

El error angular combina un sesgo y dos oscilaciones:

$$
e_{\theta,t}
=
\operatorname{rad}
\left[
0.140
+
0.025\sin(0.23t)
+
0.012\cos(0.17t)
\right]
$$

Cada error individual es pequeño, pero el sesgo angular mantiene el mismo signo durante gran parte del recorrido.

La función devuelve:

```text
incrementos medidos

factores de escala

errores laterales

errores angulares

errores longitudinales
```

---

#### Integración de la odometría

```python
def integrar_odometria(pose_inicial, incrementos_medidos):
    """Integra secuencialmente los incrementos medidos."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    incrementos_medidos = validar_trayectoria(
        incrementos_medidos,
        "incrementos medidos",
    )

    trayectoria = [pose_inicial.copy()]

    for incremento in incrementos_medidos:
        trayectoria.append(
            componer_poses_se2(trayectoria[-1], incremento)
        )

    return validar_trayectoria(
        np.asarray(trayectoria, dtype=float),
        "trayectoria estimada",
    )
```

La estimación comienza en la pose real inicial:

$$
\hat x_0=x_0^{\mathrm{real}}
$$

Después se aplica repetidamente:

$$
\hat x_t
=
\hat x_{t-1}
\oplus
\tilde u_t
$$

Por tanto:

$$
\hat x_T
=
\hat x_0
\oplus
\tilde u_1
\oplus
\tilde u_2
\oplus
\cdots
\oplus
\tilde u_T
$$

El error de una medición modifica la pose actual y también el sistema de referencia desde el que se integrarán todos los movimientos posteriores.

---

#### Creación del grafo de odometría

```python
def crear_grafo_odometria(
    trayectoria_real,
    trayectoria_estimada,
    incrementos_reales,
    incrementos_medidos,
):
    """Crea la cadena de poses y restricciones de odometría."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria_estimada = validar_trayectoria(
        trayectoria_estimada,
        "trayectoria estimada",
    )
    incrementos_reales = validar_trayectoria(
        incrementos_reales,
        "incrementos reales",
    )
    incrementos_medidos = validar_trayectoria(
        incrementos_medidos,
        "incrementos medidos",
    )

    if trayectoria_real.shape != trayectoria_estimada.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if len(incrementos_reales) != len(trayectoria_real) - 1:
        raise ValueError("Debe existir un incremento real menos que poses.")
    if incrementos_reales.shape != incrementos_medidos.shape:
        raise ValueError("Los incrementos reales y medidos deben coincidir.")

    graph = nx.Graph()

    for indice, (pose_real, pose_estimada) in enumerate(
        zip(trayectoria_real, trayectoria_estimada)
    ):
        nombre = f"x{indice}"
        graph.add_node(
            nombre,
            index=indice,
            node_type="pose",
            true_pose=pose_real.copy(),
            estimate=pose_estimada.copy(),
            dimension=3,
        )

    for indice, (incremento_real, incremento_medido) in enumerate(
        zip(incrementos_reales, incrementos_medidos),
        start=1,
    ):
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=f"odom_{indice - 1}_{indice}",
            factor_type="odometry",
            true_measurement=incremento_real.copy(),
            measurement=incremento_medido.copy(),
            variables=(f"x{indice - 1}", f"x{indice}"),
        )

    graph.graph.update(
        {
            "state_dimension": 3 * len(trayectoria_real),
            "factor_count": len(incrementos_medidos),
            "reference_frame": "x0",
            "has_loop_closure": False,
            "description": "Cadena de odometría antes de Graph SLAM",
        }
    )

    return graph
```

Esta función construye explícitamente el grafo inicial de SLAM.

Cada pose se convierte en un nodo:

```text
x0
x1
x2
...
x96
```

Cada nodo almacena:

```text
index:
índice temporal

node_type:
pose

true_pose:
pose real usada como referencia

estimate:
pose integrada mediante odometría

dimension:
3
```

Cada incremento se convierte en una arista:

```text
x0 ─ x1
x1 ─ x2
x2 ─ x3
...
x95 ─ x96
```

Cada arista almacena:

```text
factor_name

factor_type = odometry

true_measurement

measurement

variables conectadas
```

La arista entre $x_{t-1}$ y $x_t$ representa la restricción:

$$
x_t
\approx
x_{t-1}\oplus\tilde u_t
$$

Los metadatos del grafo indican:

```text
dimensión del estado:
97 × 3 = 291

número de factores:
96

referencia:
x0

cierres de ciclo:
ninguno
```

El resultado es un árbol y, concretamente, una cadena.

Al no existir restricciones redundantes, el grafo no puede detectar por sí solo que la última pose debería coincidir con la primera.

---

#### Error de posición

```python
def calcular_error_posicion(trayectoria_real, trayectoria_estimada):
    """Calcula el error euclídeo de posición en cada pose."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria_estimada = validar_trayectoria(
        trayectoria_estimada,
        "trayectoria estimada",
    )

    if trayectoria_real.shape != trayectoria_estimada.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    return np.linalg.norm(
        trayectoria_estimada[:, :2] - trayectoria_real[:, :2],
        axis=1,
    )
```

Para cada pose se calcula:

$$
e_{p,t}
=
\left\|
\hat p_t-p_t^{\mathrm{real}}
\right\|_2
$$

Este error es siempre no negativo.

El error inicial es cero porque ambas trayectorias parten de la misma pose.

El error final es:


$$
e_{p,96}
=
1.134128212\ 	ext{m}
$$

---

#### Error de orientación

```python
def calcular_error_orientacion(trayectoria_real, trayectoria_estimada):
    """Calcula el error angular firmado en cada pose."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria_estimada = validar_trayectoria(
        trayectoria_estimada,
        "trayectoria estimada",
    )

    if trayectoria_real.shape != trayectoria_estimada.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    return np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2],
                trayectoria_estimada[:, 2],
            )
        ],
        dtype=float,
    )
```

El error angular firmado es:

$$
e_{\theta,t}
=
\operatorname{wrap}
\left(
\hat\theta_t-\theta_t^{\mathrm{real}}
\right)
$$

La normalización evita que dos orientaciones equivalentes aparezcan separadas por $2\pi$.

El error angular final es:


$$
e_{	heta,96}
=
13.603527446^\circ
$$

---

#### Error de cada incremento

```python
def calcular_error_incremental(incrementos_reales, incrementos_medidos):
    """Compara cada incremento real con su medición odométrica."""

    incrementos_reales = validar_trayectoria(
        incrementos_reales,
        "incrementos reales",
    )
    incrementos_medidos = validar_trayectoria(
        incrementos_medidos,
        "incrementos medidos",
    )

    if incrementos_reales.shape != incrementos_medidos.shape:
        raise ValueError("Los incrementos deben tener la misma forma.")

    error_traslacional = np.linalg.norm(
        incrementos_medidos[:, :2] - incrementos_reales[:, :2],
        axis=1,
    )
    error_angular = np.array(
        [
            normalizar_angulo(medido - real)
            for real, medido in zip(
                incrementos_reales[:, 2],
                incrementos_medidos[:, 2],
            )
        ],
        dtype=float,
    )

    return {
        "translation": error_traslacional,
        "orientation": error_angular,
        "cumulative_translation": np.concatenate(
            ([0.0], np.cumsum(error_traslacional))
        ),
        "cumulative_orientation": np.concatenate(
            ([0.0], np.cumsum(np.abs(error_angular)))
        ),
    }
```

El error traslacional local se calcula mediante:

$$
e_{u,t}^{\mathrm{trans}}
=
\left\|
\tilde u_{t,xy}
-
u_{t,xy}^{\mathrm{real}}
\right\|_2
$$

El error angular local es:

$$
e_{u,t}^{\theta}
=
\operatorname{wrap}
\left(
\tilde u_{t,\theta}
-
u_{t,\theta}^{\mathrm{real}}
\right)
$$

Además se acumulan:

$$
E_{u,t}^{\mathrm{trans}}
=
\sum_{k=1}^{t}
e_{u,k}^{\mathrm{trans}}
$$

y:

$$
E_{u,t}^{\theta}
=
\sum_{k=1}^{t}
\left|
e_{u,k}^{\theta}
\right|
$$

El error local medio es:


```text
traslación:
2.652926 mm

orientación:
0.141703411°
```

El error local máximo es:


```text
traslación:
4.543714 mm

orientación:
0.175861310°
```

Estos errores son mucho menores que la deriva global final.

---

#### Longitud de una trayectoria

```python
def calcular_longitud_trayectoria(trayectoria):
    """Calcula la longitud euclídea recorrida por una trayectoria."""

    trayectoria = validar_trayectoria(trayectoria)
    desplazamientos = np.diff(trayectoria[:, :2], axis=0)
    return float(np.sum(np.linalg.norm(desplazamientos, axis=1)))
```

La longitud se calcula sumando las distancias entre posiciones consecutivas:

$$
L
=
\sum_{t=1}^{T}
\left\|
p_t-p_{t-1}
\right\|_2
$$

Los resultados son:


```text
longitud real:
24.687013427 m

longitud estimada:
24.867802840 m
```

---

#### Cálculo de métricas

```python
def calcular_metricas(
    trayectoria_real,
    trayectoria_estimada,
    incrementos_reales,
    incrementos_medidos,
):
    """Calcula métricas globales y locales de deriva."""

    errores_posicion = calcular_error_posicion(
        trayectoria_real,
        trayectoria_estimada,
    )
    errores_orientacion = calcular_error_orientacion(
        trayectoria_real,
        trayectoria_estimada,
    )
    errores_incrementales = calcular_error_incremental(
        incrementos_reales,
        incrementos_medidos,
    )

    longitud_real = calcular_longitud_trayectoria(trayectoria_real)
    longitud_estimada = calcular_longitud_trayectoria(trayectoria_estimada)
    cierre_real = float(
        np.linalg.norm(
            trayectoria_real[-1, :2] - trayectoria_real[0, :2]
        )
    )
    cierre_estimado = float(
        np.linalg.norm(
            trayectoria_estimada[-1, :2]
            - trayectoria_estimada[0, :2]
        )
    )
    error_final = float(errores_posicion[-1])

    return {
        "pose_count": int(len(trayectoria_real)),
        "increment_count": int(len(incrementos_reales)),
        "real_length": longitud_real,
        "estimated_length": longitud_estimada,
        "position_rmse": float(np.sqrt(np.mean(errores_posicion**2))),
        "position_mae": float(np.mean(np.abs(errores_posicion))),
        "position_max": float(np.max(errores_posicion)),
        "position_final": error_final,
        "orientation_rmse_deg": float(
            np.rad2deg(np.sqrt(np.mean(errores_orientacion**2)))
        ),
        "orientation_final_deg": float(
            np.rad2deg(errores_orientacion[-1])
        ),
        "orientation_max_deg": float(
            np.rad2deg(np.max(np.abs(errores_orientacion)))
        ),
        "real_closure_error": cierre_real,
        "estimated_closure_error": cierre_estimado,
        "drift_percent": 100.0 * error_final / longitud_real,
        "local_translation_mean": float(
            np.mean(errores_incrementales["translation"])
        ),
        "local_translation_max": float(
            np.max(errores_incrementales["translation"])
        ),
        "local_orientation_mean_deg": float(
            np.rad2deg(
                np.mean(np.abs(errores_incrementales["orientation"]))
            )
        ),
        "local_orientation_max_deg": float(
            np.rad2deg(
                np.max(np.abs(errores_incrementales["orientation"]))
            )
        ),
        "accumulated_local_translation": float(
            errores_incrementales["cumulative_translation"][-1]
        ),
        "accumulated_local_orientation_deg": float(
            np.rad2deg(
                errores_incrementales["cumulative_orientation"][-1]
            )
        ),
    }
```

La función reúne métricas locales y globales.

#### RMSE de posición

$$
\operatorname{RMSE}_p
=
\sqrt{
\frac{1}{N}
\sum_{t=0}^{T}
e_{p,t}^2
}
$$

#### MAE de posición

$$
\operatorname{MAE}_p
=
\frac{1}{N}
\sum_{t=0}^{T}
|e_{p,t}|
$$

#### Error máximo

$$
e_{p,\max}
=
\max_t e_{p,t}
$$

#### Error de cierre real

$$
e_{\mathrm{cierre}}^{\mathrm{real}}
=
\left\|
p_T^{\mathrm{real}}
-
p_0^{\mathrm{real}}
\right\|_2
$$

#### Error de cierre estimado

$$
e_{\mathrm{cierre}}^{\mathrm{odom}}
=
\left\|
\hat p_T-\hat p_0
\right\|_2
$$

#### Deriva relativa

$$
d
=
100
\frac{
e_{p,T}
}{
L_{\mathrm{real}}
}
$$

Los resultados completos son:

| Métrica | Valor |
|---|---:|
| Poses | `97` |
| Incrementos | `96` |
| Longitud real | `24.687013427 m` |
| Longitud estimada | `24.867802840 m` |
| RMSE de posición | `0.589707688 m` |
| MAE de posición | `0.497670321 m` |
| Error máximo de posición | `1.134128212 m` |
| Error final de posición | `1.134128212 m` |
| RMSE angular | `7.877119532°` |
| Error angular final | `13.603527446°` |
| Error angular máximo | `13.603527446°` |
| Error de cierre real | `0.000000000 m` |
| Error de cierre odométrico | `1.134128212 m` |
| Deriva relativa | `4.594027606%` |
| Error local medio de traslación | `2.652926120 mm` |
| Error local máximo de traslación | `4.543713745 mm` |
| Error local angular medio | `0.141703411°` |
| Error local angular máximo | `0.175861310°` |
| Error local traslacional acumulado | `0.254680907 m` |
| Error local angular acumulado | `13.603527446°` |

---

#### Construcción completa de la simulación

```python
def crear_simulacion_slam():
    """Construye toda la simulación determinista del apartado 6.1."""

    trayectoria_real = crear_trayectoria_real()
    incrementos_reales = crear_incrementos_reales(trayectoria_real)
    ruido = generar_ruido_odometrico(incrementos_reales)
    incrementos_medidos = ruido["measured_increments"]
    trayectoria_estimada = integrar_odometria(
        trayectoria_real[0],
        incrementos_medidos,
    )

    errores_posicion = calcular_error_posicion(
        trayectoria_real,
        trayectoria_estimada,
    )
    errores_orientacion = calcular_error_orientacion(
        trayectoria_real,
        trayectoria_estimada,
    )
    errores_incrementales = calcular_error_incremental(
        incrementos_reales,
        incrementos_medidos,
    )
    metricas = calcular_metricas(
        trayectoria_real,
        trayectoria_estimada,
        incrementos_reales,
        incrementos_medidos,
    )
    graph = crear_grafo_odometria(
        trayectoria_real,
        trayectoria_estimada,
        incrementos_reales,
        incrementos_medidos,
    )

    return {
        "true_trajectory": trayectoria_real,
        "estimated_trajectory": trayectoria_estimada,
        "true_increments": incrementos_reales,
        "measured_increments": incrementos_medidos,
        "position_errors": errores_posicion,
        "orientation_errors": errores_orientacion,
        "increment_translation_errors": errores_incrementales[
            "translation"
        ],
        "increment_orientation_errors": errores_incrementales[
            "orientation"
        ],
        "cumulative_increment_translation": errores_incrementales[
            "cumulative_translation"
        ],
        "cumulative_increment_orientation": errores_incrementales[
            "cumulative_orientation"
        ],
        "scale_factors": ruido["scale_factors"],
        "lateral_errors": ruido["lateral_errors"],
        "angular_noise": ruido["angular_errors"],
        "longitudinal_errors": ruido["longitudinal_errors"],
        "metrics": metricas,
        "graph": graph,
    }
```

Esta función coordina todo el experimento:

```text
crear trayectoria real

calcular incrementos reales

añadir ruido determinista

integrar la odometría

calcular errores

calcular métricas

crear el grafo
```

El diccionario devuelto contiene todos los datos necesarios para analizar la deriva:

```text
trayectoria real

trayectoria estimada

incrementos reales

incrementos medidos

errores de posición

errores angulares

errores locales

errores acumulados

componentes del ruido

métricas

grafo de odometría
```

---

#### Evolución de algunas poses

La siguiente tabla muestra cómo aumenta la separación entre ambas trayectorias:

| Pose | Posición real | Posición estimada | Error de posición | Error angular |
|---:|---|---|---:|---:|
| `0` | `(0.0000, 0.0000)` | `(0.0000, 0.0000)` | `0.000000 m` | `0.000000°` |
| `16` | `(-3.0250, 2.7713)` | `(-3.1087, 2.7015)` | `0.108976 m` | `2.452054°` |
| `32` | `(-7.4250, 2.7713)` | `(-7.5198, 2.4288)` | `0.355409 m` | `4.493317°` |
| `48` | `(-8.8000, 0.0000)` | `(-8.5953, -0.4940)` | `0.534758 m` | `6.870261°` |
| `64` | `(-7.4250, -2.7713)` | `(-6.8436, -3.0495)` | `0.644552 m` | `9.061573°` |
| `80` | `(-3.0250, -2.7713)` | `(-2.4797, -2.2365)` | `0.763728 m` | `11.262891°` |
| `96` | `(0.0000, 0.0000)` | `(-0.1383, 1.1257)` | `1.134128 m` | `13.603527°` |

La primera pose coincide exactamente.

A medida que se integran incrementos, la orientación estimada se separa de la real.

Esa diferencia angular modifica la dirección de los desplazamientos siguientes y provoca una desviación espacial creciente.

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    visible_true_count=0,
    visible_estimated_count=0,
    active_index=None,
    show_true=False,
    show_estimated=False,
    show_error_vector=False,
    show_error_history=False,
    show_increment=False,
    show_metrics=False,
    show_loop_closure=False,
    show_connections=False,
):
    """Crea un estado autocontenido de la explicación."""

    return {
        "phase": str(phase),
        "message": str(message),
        "visible_true_count": int(visible_true_count),
        "visible_estimated_count": int(visible_estimated_count),
        "active_index": None if active_index is None else int(active_index),
        "show_true": bool(show_true),
        "show_estimated": bool(show_estimated),
        "show_error_vector": bool(show_error_vector),
        "show_error_history": bool(show_error_history),
        "show_increment": bool(show_increment),
        "show_metrics": bool(show_metrics),
        "show_loop_closure": bool(show_loop_closure),
        "show_connections": bool(show_connections),
    }
```

Cada estado guarda únicamente información calculada por el script principal:

```text
fase

mensaje

número de poses reales visibles

número de poses estimadas visibles

pose activa

trayectorias que deben aparecer

vector de error

historial de error

incremento actual

métricas

cierre de ciclo conceptual

conexiones con Graph SLAM
```

La función no dibuja la figura. Solo prepara una descripción autocontenida de cada paso.

---

#### Creación de la secuencia completa

```python
def crear_estados_animacion(simulacion):
    """Crea la secuencia completa de la introducción a SLAM."""

    numero_poses = len(simulacion["true_trajectory"])
    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "SLAM estima simultáneamente la trayectoria del robot y el mapa.",
        repeat=3,
    )

    add(
        "ground_truth",
        "Primero se presenta la trayectoria real utilizada como referencia.",
        repeat=2,
        show_true=True,
        visible_true_count=1,
    )

    paso_revelado = 4
    for count in range(1, numero_poses + 1, paso_revelado):
        add(
            "ground_truth",
            "La trayectoria real es cerrada: el robot vuelve al punto inicial.",
            show_true=True,
            visible_true_count=min(count, numero_poses),
        )

    if states[-1]["visible_true_count"] != numero_poses:
        add(
            "ground_truth",
            "La trayectoria real completa servirá como ground truth.",
            repeat=2,
            show_true=True,
            visible_true_count=numero_poses,
        )

    add(
        "odometry_model",
        "La odometría mide incrementos locales con errores muy pequeños.",
        repeat=3,
        show_true=True,
        visible_true_count=numero_poses,
        show_increment=True,
        active_index=1,
    )

    for index in range(1, numero_poses):
        add(
            "integration",
            "Cada incremento ruidoso se compone con la estimación anterior.",
            show_true=True,
            show_estimated=True,
            visible_true_count=numero_poses,
            visible_estimated_count=index + 1,
            active_index=index,
            show_error_vector=True,
            show_error_history=True,
            show_increment=True,
        )

    add(
        "drift",
        "Los errores locales se han acumulado y la trayectoria estimada ya no cierra.",
        repeat=4,
        show_true=True,
        show_estimated=True,
        visible_true_count=numero_poses,
        visible_estimated_count=numero_poses,
        active_index=numero_poses - 1,
        show_error_vector=True,
        show_error_history=True,
        show_metrics=True,
        show_loop_closure=True,
    )

    add(
        "loop_closure",
        "Reconocer el lugar inicial permitiría añadir un cierre de ciclo.",
        repeat=4,
        show_true=True,
        show_estimated=True,
        visible_true_count=numero_poses,
        visible_estimated_count=numero_poses,
        active_index=numero_poses - 1,
        show_error_vector=True,
        show_error_history=True,
        show_metrics=True,
        show_loop_closure=True,
        show_connections=True,
    )

    add(
        "summary",
        "Graph SLAM utilizará restricciones redundantes para redistribuir la deriva.",
        repeat=4,
        show_true=True,
        show_estimated=True,
        visible_true_count=numero_poses,
        visible_estimated_count=numero_poses,
        active_index=numero_poses - 1,
        show_error_vector=True,
        show_error_history=True,
        show_metrics=True,
        show_loop_closure=True,
        show_connections=True,
    )

    for step, state in enumerate(states, start=1):
        state["step"] = step
        state["total_steps"] = len(states)

    return states
```

La secuencia didáctica se organiza así:

1. introducción a SLAM;
2. presentación de la trayectoria real;
3. aparición progresiva del ground truth;
4. explicación de la odometría;
5. integración de los 96 incrementos;
6. crecimiento del error;
7. comparación final;
8. señalamiento del error de cierre;
9. introducción conceptual de un cierre de ciclo;
10. conexión con Graph SLAM;
11. resumen final.

La demostración contiene:


```text
141 estados
```

Durante la fase de integración, cada estado muestra una pose adicional de la trayectoria estimada.

Así se observa que la deriva no aparece de golpe, sino como consecuencia de componer muchas mediciones ligeramente incorrectas.

---

#### Validación del grafo de odometría

```python
def validar_grafo_odometria(graph, simulacion):
    """Valida la cadena de poses antes de introducir cierres de ciclo."""

    numero_poses = len(simulacion["true_trajectory"])
    numero_incrementos = numero_poses - 1

    if graph.number_of_nodes() != numero_poses:
        raise ValueError("El grafo debe contener una variable por pose.")
    if graph.number_of_edges() != numero_incrementos:
        raise ValueError("El grafo debe contener una arista por incremento.")
    if not nx.is_tree(graph):
        raise ValueError("La odometría inicial debe formar una cadena sin ciclos.")
    if graph.graph.get("has_loop_closure"):
        raise ValueError("Este ejemplo todavía no debe contener cierres de ciclo.")

    for indice in range(numero_incrementos):
        if not graph.has_edge(f"x{indice}", f"x{indice + 1}"):
            raise ValueError("Falta una arista de odometría consecutiva.")
```

La función exige:

- un nodo por pose;
- una arista por incremento;
- conectividad completa;
- estructura de árbol;
- ausencia de cierres de ciclo;
- una arista entre cada par de poses consecutivas.

Los resultados son:


```text
nodos:
97

aristas:
96

es un árbol:
True

contiene cierre de ciclo:
False
```

La cadena tiene exactamente:

$$
|E|=|V|-1
$$

por lo que no existe redundancia para corregir la deriva.

---

#### Validación de la odometría

```python
def validar_odometria(simulacion):
    """Comprueba coherencia geométrica y reproducibilidad."""

    real = validar_trayectoria(
        simulacion["true_trajectory"],
        "trayectoria real",
    )
    estimada = validar_trayectoria(
        simulacion["estimated_trajectory"],
        "trayectoria estimada",
    )
    incrementos_reales = validar_trayectoria(
        simulacion["true_increments"],
        "incrementos reales",
    )
    incrementos_medidos = validar_trayectoria(
        simulacion["measured_increments"],
        "incrementos medidos",
    )

    if real.shape != estimada.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if len(incrementos_reales) != len(real) - 1:
        raise ValueError("Debe existir un incremento menos que poses.")
    if incrementos_reales.shape != incrementos_medidos.shape:
        raise ValueError("Los incrementos deben tener la misma forma.")
    if not np.allclose(real[0], estimada[0], atol=1e-12):
        raise ValueError("Las dos trayectorias deben comenzar en la misma pose.")

    cierre_real = np.linalg.norm(real[-1, :2] - real[0, :2])
    if cierre_real > TOLERANCIA_CIERRE_REAL:
        raise ValueError("La trayectoria real debe cerrar exactamente.")

    reintegrada = integrar_odometria(real[0], incrementos_medidos)
    if not np.allclose(
        reintegrada,
        estimada,
        atol=TOLERANCIA_REINTEGRACION,
        rtol=0.0,
    ):
        raise ValueError("La trayectoria estimada no coincide con la reintegración.")

    ruido_repetido = generar_ruido_odometrico(incrementos_reales)
    if not np.array_equal(
        ruido_repetido["measured_increments"],
        incrementos_medidos,
    ):
        raise ValueError("El ruido odométrico debe ser determinista.")
```

Esta función comprueba:

- igualdad de dimensiones;
- una medición menos que poses;
- inicio común;
- cierre exacto de la trayectoria real;
- reproducción de la trayectoria estimada al reintegrar;
- determinismo del modelo de ruido.

La reintegración debe cumplir:

$$
\hat X_{\mathrm{recalculada}}
=
\hat X_{\mathrm{almacenada}}
$$

dentro de una tolerancia de:

$$
10^{-10}
$$

---

#### Validación completa de resultados

```python
def validar_resultados(simulacion, states):
    """Ejecuta todas las comprobaciones matemáticas y didácticas."""

    validar_odometria(simulacion)
    validar_grafo_odometria(simulacion["graph"], simulacion)

    metricas = simulacion["metrics"]
    errores_posicion = simulacion["position_errors"]
    errores_orientacion = simulacion["orientation_errors"]

    if not np.all(np.isfinite(errores_posicion)):
        raise ValueError("Los errores de posición deben ser finitos.")
    if not np.all(np.isfinite(errores_orientacion)):
        raise ValueError("Los errores angulares deben ser finitos.")
    if np.any(errores_posicion < 0.0):
        raise ValueError("Los errores de posición no pueden ser negativos.")
    if metricas["position_final"] < 0.75:
        raise ValueError("La deriva final debe ser visualmente apreciable.")
    if metricas["estimated_closure_error"] < 0.75:
        raise ValueError("La odometría debe terminar lejos de la pose inicial.")
    if metricas["real_closure_error"] > TOLERANCIA_CIERRE_REAL:
        raise ValueError("La trayectoria real debe cerrar.")
    if metricas["local_translation_max"] >= metricas["position_final"]:
        raise ValueError("El error local debe ser menor que la deriva global.")
    if metricas["local_orientation_max_deg"] >= abs(
        metricas["orientation_final_deg"]
    ):
        raise ValueError("El error angular local debe ser menor que el acumulado.")
    if len(states) < 120:
        raise ValueError("La demostración debe contener al menos 120 estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1].get("show_true"):
        raise ValueError("La imagen final debe mostrar la trayectoria real.")
    if not states[-1].get("show_estimated"):
        raise ValueError("La imagen final debe mostrar la odometría.")
    if not states[-1].get("show_error_history"):
        raise ValueError("La imagen final debe mostrar el historial de error.")
    if not states[-1].get("show_loop_closure"):
        raise ValueError("La imagen final debe señalar el error de cierre.")

    return {
        "pose_count": metricas["pose_count"],
        "increment_count": metricas["increment_count"],
        "state_count": len(states),
        "graph_nodes": simulacion["graph"].number_of_nodes(),
        "graph_edges": simulacion["graph"].number_of_edges(),
        "real_length": metricas["real_length"],
        "estimated_length": metricas["estimated_length"],
        "position_final": metricas["position_final"],
        "orientation_final_deg": metricas["orientation_final_deg"],
        "position_rmse": metricas["position_rmse"],
        "position_max": metricas["position_max"],
        "drift_percent": metricas["drift_percent"],
        "local_translation_mean": metricas["local_translation_mean"],
        "local_orientation_mean_deg": metricas[
            "local_orientation_mean_deg"
        ],
    }
```

La validación final exige:

- errores finitos;
- errores de posición no negativos;
- deriva final visualmente apreciable;
- error de cierre odométrico superior a $0.75$ m;
- cierre real exacto;
- errores locales menores que la deriva global;
- al menos 120 estados;
- presencia de ambas trayectorias en el estado final;
- historial de error;
- señalización del error de cierre.

El resumen validado es:

| Magnitud | Resultado |
|---|---:|
| Poses | `97` |
| Incrementos | `96` |
| Estados | `141` |
| Nodos del grafo | `97` |
| Aristas del grafo | `96` |
| Longitud real | `24.687013427 m` |
| Longitud estimada | `24.867802840 m` |
| Error final de posición | `1.134128212 m` |
| Error final de orientación | `13.603527446°` |
| RMSE de posición | `0.589707688 m` |
| Error máximo | `1.134128212 m` |
| Deriva relativa | `4.594027606%` |
| Error local medio de traslación | `2.652926120 mm` |
| Error local angular medio | `0.141703411°` |

La comparación principal es:

```text
error local medio:
2.653 mm y 0.1417°

error global final:
1.134 m y 13.604°
```

La idea matemática es:

```text
errores locales pequeños
no implican
una trayectoria global precisa
```

El error angular acumulado coincide prácticamente con la suma de los errores angulares locales absolutos:


$$
\sum_t
|e_{u,t}^	heta|
=
13.603527446^\circ
$$

y produce una orientación final desviada:


$$
e_{	heta,T}
=
13.603527446^\circ
$$

La conclusión del código es:

```text
la odometría proporciona una buena relación local

pero carece de una referencia global permanente

sin observaciones redundantes,
la cadena no puede detectar su propia deriva

un cierre de ciclo añadiría una restricción
entre poses temporalmente alejadas

Graph SLAM podría entonces redistribuir
el error por toda la trayectoria
```

---

### 6.1.46. Resultado visual

![Introducción a SLAM: deriva acumulada de la odometría](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/01_slam_deriva_odometria.png)

La imagen final compara la trayectoria real cerrada con la trayectoria obtenida al integrar la odometría ruidosa.

En el panel principal aparecen:

- la trayectoria real;
- la trayectoria estimada;
- el punto inicial común;
- la última pose real;
- la última pose estimada;
- orientaciones seleccionadas;
- el vector de error final;
- una indicación del cierre de ciclo que todavía no existe en el grafo.

La trayectoria real vuelve exactamente al inicio:

$$
e_{\mathrm{cierre}}^{\mathrm{real}}
=
0
$$

Sin embargo, la odometría termina desplazada:


$$
e_{\mathrm{cierre}}^{\mathrm{odom}}
=
1.134128212\ 	ext{m}
$$

La separación no procede de una única medición incorrecta. Se forma al integrar 96 incrementos con errores pequeños.

La gráfica de error de posición muestra cómo:

$$
e_{p,t}
=
\left\|
\hat p_t-p_t^{\mathrm{real}}
\right\|_2
$$

evoluciona durante el recorrido.

La gráfica angular muestra:

$$
e_{\theta,t}
=
\operatorname{wrap}
\left(
\hat\theta_t-\theta_t^{\mathrm{real}}
\right)
$$

El resultado final resume:

```text
longitud real:
24.687 m

error final:
1.134 m

error angular final:
13.604°

deriva relativa:
4.594 %
```

La figura permite distinguir dos escalas de error:

```text
escala local:
milímetros y décimas de grado

escala global:
más de un metro y más de trece grados
```

El mensaje visual principal es:

```text
la odometría conserva razonablemente
los movimientos consecutivos

pero la trayectoria completa
se deforma y deja de cerrar
```

La indicación entre la pose final y la inicial introduce el siguiente paso de Graph SLAM: añadir una restricción de cierre de ciclo y optimizar conjuntamente todas las poses.

---

### 6.1.47. Vídeo o demostración visual

[01_slam_deriva_odometria.webm](https://github.com/user-attachments/assets/f3039297-0679-45c5-b826-08de66d382ef)

El vídeo muestra toda la simulación desde la trayectoria real hasta la introducción del cierre de ciclo.

La secuencia comienza presentando el problema de SLAM:

```text
el robot necesita estimar
su trayectoria y el mapa

las mediciones disponibles
contienen ruido
```

Después se dibuja progresivamente la trayectoria real cerrada.

Esta trayectoria actúa como *ground truth* y permite evaluar la estimación.

A continuación se presenta el modelo odométrico.

Para cada paso se comparan:

$$
u_t^{\mathrm{real}}
$$

y:

$$
\tilde u_t
$$

La nueva pose estimada se calcula mediante:

$$
\hat x_t
=
\hat x_{t-1}
\oplus
\tilde u_t
$$

La animación avanza pose a pose.

En cada fotograma se muestran:

```text
incremento actual

trayectoria real ya conocida

trayectoria odométrica integrada

pose real actual

pose estimada actual

vector entre ambas posiciones

error global de posición

error angular

error local del incremento
```

Al comienzo, ambas trayectorias están prácticamente superpuestas.

Después de varios incrementos aparece una separación pequeña.

Los errores angulares modifican la dirección desde la que se integran los movimientos posteriores, por lo que la separación aumenta.

La gráfica de error se actualiza simultáneamente:

$$
e_{p,0},
e_{p,1},
\ldots,
e_{p,t}
$$

La secuencia completa integra:

```text
96 incrementos

97 poses

141 estados didácticos
```

Cuando el robot real completa el recorrido:

```text
la trayectoria real vuelve al inicio

la trayectoria estimada termina desplazada

las orientaciones finales tampoco coinciden
```

El vídeo muestra entonces las métricas finales:


```text
error final de posición:
1.134128 m

error final de orientación:
13.603527°

RMSE de posición:
0.589708 m

error máximo:
1.134128 m

deriva relativa:
4.594 %
```

Después se señala una posible observación entre la pose final y el lugar inicial.

Esa observación se interpreta como un cierre de ciclo:

$$
x_{96}
\longleftrightarrow
x_0
$$

Antes del cierre, el grafo es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x96
```

Después de reconocer el lugar inicial podría añadirse:

```text
x0 ─ x1 ─ x2 ─ ... ─ x96
╰─────────────────────╯
       cierre
```

El vídeo no optimiza todavía la trayectoria.

Su objetivo es explicar por qué esa optimización será necesaria.

La última fase conecta el ejemplo con Graph SLAM:

```text
odometría:
restricciones locales consecutivas

cierre de ciclo:
restricción de largo alcance

Graph SLAM:
optimización conjunta de todas las poses
```

El mensaje final es:

```text
la deriva no se corrige
modificando solo la última pose

la nueva restricción afecta
a toda la trayectoria

la optimización redistribuye
el error acumulado
```

---

### 6.1.48. Resumen rápido

- SLAM significa localización y mapeado simultáneos.
- El robot desconoce su trayectoria exacta.
- El robot también desconoce el mapa.
- Localización y mapeado están acoplados.
- Una pose 2D contiene posición y orientación.
- Una pose 3D pertenece normalmente a $SE(3)$.
- La trayectoria contiene una secuencia de poses.
- El ground truth se utiliza para evaluar.
- La odometría mide movimiento relativo.
- Los incrementos se integran para formar una trayectoria.
- Cada incremento contiene ruido.
- Los errores se acumulan mediante composición.
- La deriva es el crecimiento progresivo del error.
- Un error angular afecta a movimientos posteriores.
- El error local puede ser pequeño.
- El error global puede ser grande.
- Una trayectoria real cerrada puede no cerrar en odometría.
- Los encoders proporcionan movimiento de ruedas.
- La IMU proporciona aceleraciones y velocidades angulares.
- Las cámaras observan características del entorno.
- El LiDAR mide geometría mediante distancias.
- GNSS puede proporcionar referencias globales.
- Los landmarks se observan desde varias poses.
- Un mapa puede ser métrico.
- Un mapa puede ser topológico.
- El modelo de movimiento genera predicciones.
- El modelo de observación predice mediciones.
- Los residuos comparan medición y predicción.
- La asociación de datos decide correspondencias.
- Un cierre de ciclo reconoce un lugar anterior.
- Los cierres pueden corregir deriva global.
- Un falso cierre puede deformar todo el mapa.
- El front-end genera restricciones.
- El back-end optimiza las variables.
- SLAM puede formularse probabilísticamente.
- La estimación MAP produce mínimos cuadrados ponderados.
- Los factores representan mediciones.
- Las variables representan poses y mapa.
- Los priors fijan el sistema de referencia.
- Sin un prior puede existir libertad de gauge.
- Las funciones de SLAM suelen ser no lineales.
- La optimización se realiza iterativamente.
- Los jacobianos describen dependencias locales.
- Las matrices resultantes son dispersas.
- Graph SLAM utiliza toda la trayectoria.
- Las observaciones redundantes mejoran la consistencia.
- La deriva motiva el uso de cierres de ciclo.
- ORB-SLAM3 es una conexión con SLAM visual y visual-inercial.
- OpenCV proporciona herramientas de visión útiles para el front-end.
- ROS 2 y Gazebo permiten integrar y simular sistemas robóticos.

---

### 6.1.49. Conexiones con otras páginas y herramientas

| Página, herramienta o concepto | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce variables y factores |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define el residuo de cada observación |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Convierte errores en un objetivo global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Pondera las mediciones según su confianza |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | Fija el marco global |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Explica linealización y actualización iterativa |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Explica por qué Graph SLAM puede escalar |
| ORB-SLAM3 | Ejemplo de conexión con SLAM visual, estéreo, RGB-D y visual-inercial |
| TFG | Permite aplicar la teoría a un sistema robótico completo |
| OpenCV | Detección, descripción, correspondencias y geometría de imágenes |
| ROS 2 | Comunicación entre sensores, estimadores, mapas y control |
| Gazebo | Simulación de robots, sensores y trayectorias con referencia conocida |
| Odometría visual | Estima movimiento mediante imágenes consecutivas |
| Odometría LiDAR | Estima movimiento mediante alineamiento de escaneos |
| Fusión sensorial | Combina fuentes con errores complementarios |
| Cierre de ciclo | Introduce restricciones de largo alcance |
| Pose graph | Representa poses y relaciones relativas |
| Factor graph | Representa explícitamente variables y factores |
| Graph SLAM | Optimiza globalmente el conjunto de restricciones |

---

### 6.1.50. Siguiente lectura recomendada

Después de comprender la deriva de odometría, la continuidad natural es:

```text
odometría relativa
→ trayectoria con deriva
→ observación repetida
→ cierre de ciclo
→ restricción de largo alcance
→ optimización global
```

Las siguientes lecturas recomendadas son:

1. **Modelo probabilístico de SLAM**  
   Para interpretar la estimación conjunta de trayectoria y mapa.

2. **Front-end y asociación de datos**  
   Para comprender cómo se generan las restricciones.

3. **Pose Graph SLAM**  
   Para representar cada pose como un vértice y cada medición como una arista.

4. **Cierres de ciclo**  
   Para corregir la deriva acumulada.

5. **Graph SLAM**  
   Para construir y optimizar el sistema global completo.

6. **SLAM visual y visual-inercial**  
   Para conectar cámaras, IMU, ORB-SLAM3 y OpenCV.

7. **ROS 2 y Gazebo**  
   Para integrar la teoría en una arquitectura robótica y realizar experimentos reproducibles.

> **Idea de continuidad:**  
> La odometría permite construir una primera estimación de la trayectoria, pero sus errores se acumulan. SLAM incorpora observaciones redundantes y Graph SLAM las transforma en restricciones globales capaces de corregir poses anteriores y producir un mapa coherente.

---

<a id="6-2-pose-graph-slam"></a>

## 6.2. Pose Graph SLAM

Pose Graph SLAM representa la trayectoria de un robot mediante un grafo en el que:

```text
vértices:
poses del robot

aristas:
mediciones relativas entre poses
```

Cada pose describe dónde se encontraba el robot y cuál era su orientación en un instante o fotograma clave.

Cada arista expresa una relación geométrica medida entre dos poses.

```text
pose anterior
+
movimiento medido
≈
pose siguiente
```

La odometría crea normalmente restricciones entre poses consecutivas.

Los cierres de ciclo crean restricciones entre poses alejadas en el tiempo.

Un prior fija una pose al sistema de referencia global.

El objetivo es encontrar la configuración de poses que satisface de la forma más coherente posible todas las restricciones.

$$
X^*
=
\arg\min_X
\sum_k
e_k(X)^T
\Omega_k
e_k(X)
$$

donde:

- $X$ contiene todas las poses;
- $e_k(X)$ es el residuo de una restricción;
- $\Omega_k$ es su matriz de información.

```mermaid
flowchart LR
    O["Odometría"]
    P["Prior"]
    C["Cierres de ciclo"]
    G["Pose graph"]
    R["Residuos"]
    J["Jacobianos"]
    H["Sistema disperso"]
    X["Trayectoria optimizada"]

    O --> G
    P --> G
    C --> G
    G --> R
    R --> J
    J --> H
    H --> X

    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam"
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal"
```

La idea central es:

```text
la odometría construye una trayectoria inicial

la deriva deforma esa trayectoria

los cierres de ciclo añaden información redundante

la optimización redistribuye el error

el resultado es una trayectoria globalmente coherente
```

---

### 6.2.1. Idea central

Pose Graph SLAM no estima directamente una imagen completa del entorno ni todos los puntos observados.

Su variable principal es la trayectoria del robot:

$$
X=
\left\{
x_0,x_1,\ldots,x_N
\right\}
$$

Las mediciones indican cómo deberían relacionarse algunas de esas poses.

La optimización busca poses que sean compatibles simultáneamente con:

- la odometría;
- los cierres de ciclo;
- los priors;
- otras mediciones relativas o absolutas.

---

### 6.2.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir Pose Graph SLAM;
2. identificar las variables del problema;
3. interpretar una pose como un vértice;
4. interpretar una medición como una arista;
5. distinguir odometría y cierre de ciclo;
6. explicar el papel de un prior;
7. construir conceptualmente un pose graph 2D;
8. escribir un vector global de poses;
9. representar una pose en \(SE(2)\);
10. calcular una transformación relativa;
11. interpretar una medición relativa;
12. construir una predicción relativa;
13. definir un residuo de pose;
14. comprender el uso de \(\operatorname{Log}\);
15. interpretar la incertidumbre de una arista;
16. interpretar una matriz de información;
17. formular el coste global;
18. distinguir coste local y coste total;
19. comprender la deriva odométrica;
20. interpretar un grafo en cadena;
21. interpretar un cierre de ciclo;
22. explicar por qué el cierre afecta a muchas poses;
23. entender la redundancia de restricciones;
24. reconocer la libertad de gauge;
25. comprender por qué hace falta un prior;
26. explicar la inicialización;
27. comprender la linealización;
28. identificar jacobianos locales;
29. construir conceptualmente \(H\) y \(g\);
30. reconocer la estructura dispersa;
31. interpretar Gauss-Newton;
32. interpretar Levenberg-Marquardt;
33. aplicar incrementos locales a poses;
34. reconocer criterios de convergencia;
35. comparar trayectoria inicial y optimizada;
36. interpretar la redistribución del error;
37. comprender por qué no basta con mover la última pose;
38. reconocer cierres de ciclo falsos;
39. comprender el uso de kernels robustos;
40. distinguir optimización batch e incremental;
41. comprender el papel de los keyframes;
42. distinguir Pose Graph SLAM 2D y 3D;
43. reconocer errores de modelado;
44. interpretar métricas de evaluación;
45. conectar Pose Graph SLAM con Graph SLAM;
46. conectar el problema con la odometría;
47. conectar el problema con priors;
48. conectar el problema con optimización;
49. conectar el problema con loop closure;
50. preparar la implementación del ejemplo.

---

### 6.2.3. Qué es un pose graph

Un pose graph es un grafo:

$$
G=(V,E)
$$

en el que:

$$
V=
\left\{
x_0,x_1,\ldots,x_N
\right\}
$$

representa poses y:

$$
E=
\left\{
z_{ij}
\right\}
$$

representa mediciones entre pares de poses.

Cada arista indica:

```text
desde la pose xi

hasta la pose xj

se ha medido una transformación zij
```

---

### 6.2.4. Vértices como poses

En 2D, cada vértice contiene:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

Por tanto, cada nodo tiene tres grados de libertad:

```text
posición horizontal

posición vertical

orientación
```

La posición por sí sola no define completamente una pose.

---

### 6.2.5. Aristas como mediciones relativas

Una arista entre $x_i$ y $x_j$ contiene una medición:

$$
z_{ij}
$$

que aproxima:

$$
x_i^{-1}\oplus x_j
$$

La medición se expresa normalmente en el sistema de referencia de $x_i$.

Puede contener:

$$
z_{ij}
=
\begin{bmatrix}
\Delta x_{ij}\\
\Delta y_{ij}\\
\Delta\theta_{ij}
\end{bmatrix}
$$

---

### 6.2.6. Ejemplo mínimo

Consideremos tres poses:

```text
x0 ─ x1 ─ x2
```

Las restricciones son:

$$
z_{01}
$$

y:

$$
z_{12}
$$

La trayectoria inicial puede calcularse integrando:

$$
x_1
=
x_0\oplus z_{01}
$$

$$
x_2
=
x_1\oplus z_{12}
$$

Si solo existen estas aristas, el grafo es una cadena sin redundancia.

---

### 6.2.7. Odometría como restricción

La odometría crea factores entre poses consecutivas:

$$
x_{i-1}
\longleftrightarrow
x_i
$$

La medición es:

$$
z_{i-1,i}^{\mathrm{odom}}
$$

y expresa el movimiento observado entre ambos instantes.

En una trayectoria larga:

```text
x0 ─ x1 ─ x2 ─ x3 ─ ... ─ xN
```

---

### 6.2.8. Acumulación de deriva

Cada medición odométrica contiene un error pequeño:

$$
\tilde z_{i-1,i}
=
z_{i-1,i}^{\mathrm{real}}
\oplus
n_i
$$

Al integrar muchas mediciones:

$$
\hat x_N
=
x_0
\oplus
\tilde z_{01}
\oplus
\tilde z_{12}
\oplus
\cdots
\oplus
\tilde z_{N-1,N}
$$

los errores se acumulan.

---

### 6.2.9. El prior

Un prior fija una pose respecto a un sistema de referencia conocido.

Normalmente se añade sobre la primera pose:

$$
x_0
\approx
z_0
$$

La estructura es:

```text
prior ─ x0 ─ x1 ─ x2 ─ ...
```

El prior no tiene que representar necesariamente una medición física externa.

También puede definir arbitrariamente el origen del mapa.

---

### 6.2.10. Libertad de gauge

Si todas las restricciones son relativas, trasladar o rotar todo el grafo no cambia los residuos.

Para cualquier transformación global $T$:

$$
x_i'
=
T\oplus x_i
$$

produce relaciones relativas equivalentes.

En 2D existen tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

Sin un prior, el sistema puede ser singular.

---

### 6.2.11. Cierre de ciclo

Un cierre de ciclo conecta dos poses alejadas temporalmente:

$$
x_i
\longleftrightarrow
x_j
$$

con:

$$
|i-j|\gg1
$$

Ejemplo:

```text
x0 ─ x1 ─ x2 ─ x3 ─ x4 ─ x5
╰──────────────────────────╯
            cierre
```

La medición indica que ambas poses están relacionadas por una transformación observada.

---

### 6.2.12. Reconocimiento de un lugar anterior

Un cierre aparece cuando el front-end detecta que el robot ha regresado a una zona ya visitada.

Puede utilizar:

- características visuales;
- descriptores de imagen;
- alineamiento de escaneos;
- landmarks;
- balizas;
- información semántica;
- GNSS;
- detección de lugares.

Después del reconocimiento debe verificarse geométricamente la transformación.

---

### 6.2.13. Redundancia de restricciones

En una cadena pura existe un único camino entre dos poses.

Con un cierre de ciclo aparecen varios caminos.

Por ejemplo, entre $x_0$ y $x_5$:

```text
camino odométrico:
x0 → x1 → x2 → x3 → x4 → x5

medición directa:
x0 → x5
```

Si ambos caminos no coinciden, el grafo contiene una inconsistencia medible.

---

### 6.2.14. Ciclo y error de cierre

La composición de mediciones alrededor de un ciclo ideal debería aproximar la identidad:

$$
z_{01}
\oplus
z_{12}
\oplus
z_{23}
\oplus
z_{30}
\approx
I
$$

Si no ocurre:

$$
z_{01}
\oplus
z_{12}
\oplus
z_{23}
\oplus
z_{30}
\neq
I
$$

existe un error acumulado.

---

### 6.2.15. Vector global de estado

Con $N+1$ poses 2D:

$$
X=
\begin{bmatrix}
x_0\\
x_1\\
\vdots\\
x_N
\end{bmatrix}
$$

y:

$$
X\in\mathbb{R}^{3(N+1)}
$$

Esta representación vectorial sirve para construir el sistema lineal local.

Geométricamente, cada bloque sigue representando una pose de \(SE(2)\).

---

### 6.2.16. Representación en \(SE(2)\)

Una pose puede representarse mediante:

$$
T_i=
\begin{bmatrix}
R_i&t_i\\
0&1
\end{bmatrix}
$$

con:

$$
R_i=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
$$

y:

$$
t_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

---

### 6.2.17. Composición de poses

La composición:

$$
x_a\oplus x_b
$$

equivale a:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

La transformación $x_b$ se interpreta en el sistema de referencia de $x_a$.

---

### 6.2.18. Inversa de una pose

Para:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

la inversa es:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

La inversa cambia el sentido de la transformación.

---

### 6.2.19. Predicción relativa

Dadas dos estimaciones actuales:

$$
x_i
$$

y:

$$
x_j
$$

la predicción de la medición es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

La predicción responde:

```text
según las poses actuales,
¿qué transformación debería observarse
entre xi y xj?
```

---

### 6.2.20. Residuo de una arista

El residuo compara:

```text
medición:
zij

predicción:
x_i⁻¹ ⊕ x_j
```

Una forma geométrica es:

$$
e_{ij}
=
\operatorname{Log}
\left(
z_{ij}^{-1}
\oplus
x_i^{-1}
\oplus
x_j
\right)
$$

Si la predicción coincide con la medición:

$$
e_{ij}\approx0
$$

---

### 6.2.21. Por qué no siempre se resta directamente

Las poses no forman un espacio vectorial euclídeo global.

Una resta como:

$$
x_j-x_i
$$

no representa correctamente todas las composiciones de rotaciones y traslaciones.

Por ello se utilizan:

- composición;
- inversión;
- mapas exponencial y logarítmico;
- incrementos locales.

---

### 6.2.22. Mapa logarítmico

El operador:

$$
\operatorname{Log}
$$

transforma un error de pose cercano a la identidad en un vector local.

En 2D:

$$
e_{ij}
\in
\mathbb{R}^3
$$

Sus componentes representan aproximadamente:

```text
error local en x

error local en y

error angular
```

---

### 6.2.23. Residuo del prior

Para un prior $z_0$ sobre $x_0$:

$$
e_0
=
\operatorname{Log}
\left(
z_0^{-1}\oplus x_0
\right)
$$

Este factor depende de una sola variable.

Su jacobiano global tendrá un bloque no nulo únicamente en las columnas de $x_0$.

---

### 6.2.24. Incertidumbre de una arista

Cada medición tiene una covarianza:

$$
\Sigma_{ij}
$$

En 2D puede ser:

$$
\Sigma_{ij}
\in
\mathbb{R}^{3\times3}
$$

La diagonal puede contener incertidumbres de:

```text
traslación local en x

traslación local en y

orientación
```

---

### 6.2.25. Matriz de información

La matriz de información es:

$$
\Omega_{ij}
=
\Sigma_{ij}^{-1}
$$

Una medición precisa produce una información alta.

Una medición incierta produce una información baja.

El coste ponderado de la arista es:

$$
F_{ij}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

---

### 6.2.26. Función de coste global

El coste del pose graph es:

$$
F(X)
=
e_0^T\Omega_0e_0
+
\sum_{(i,j)\in E}
e_{ij}(X)^T
\Omega_{ij}
e_{ij}(X)
$$

La solución es:

$$
X^*
=
\arg\min_XF(X)
$$

No se optimiza una arista de forma aislada.

Se busca una configuración que equilibre todas las restricciones.

---

### 6.2.27. Coste de odometría y coste de cierre

Puede separarse:

$$
F(X)
=
F_{\mathrm{prior}}
+
F_{\mathrm{odom}}
+
F_{\mathrm{loop}}
$$

donde:

$$
F_{\mathrm{odom}}
=
\sum_{(i,j)\in E_{\mathrm{odom}}}
e_{ij}^T\Omega_{ij}e_{ij}
$$

y:

$$
F_{\mathrm{loop}}
=
\sum_{(i,j)\in E_{\mathrm{loop}}}
e_{ij}^T\Omega_{ij}e_{ij}
$$

---

### 6.2.28. Trayectoria inicial

La optimización necesita una estimación inicial:

$$
X^{(0)}
$$

Una inicialización común es integrar la odometría:

$$
x_i^{(0)}
=
x_{i-1}^{(0)}
\oplus
z_{i-1,i}^{\mathrm{odom}}
$$

Esta trayectoria puede contener deriva, pero suele conservar la continuidad local.

---

### 6.2.29. Importancia de la inicialización

El coste es no lineal.

Una mala inicialización puede producir:

- convergencia lenta;
- mínimos locales;
- pasos inválidos;
- asociaciones geométricamente incoherentes;
- divergencia.

La odometría suele proporcionar una inicialización útil porque mantiene poses consecutivas relativamente próximas.

---

### 6.2.30. Linealización

En una iteración:

$$
X
\leftarrow
X\oplus\Delta X
$$

Cada residuo se aproxima por:

$$
e_k(X\oplus\Delta X)
\approx
e_k(X)
+
J_k\Delta X
$$

donde:

$$
J_k
=
\frac{\partial e_k}
{\partial\Delta X}
$$

es el jacobiano local.

---

### 6.2.31. Jacobianos de una arista

Una arista entre $x_i$ y $x_j$ depende solo de esas dos poses.

Sus bloques son:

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
{\partial\Delta x_j}
$$

La fila global tiene el patrón:

$$
J_{ij}
=
\begin{bmatrix}
0&\cdots&A_{ij}&\cdots&B_{ij}&\cdots&0
\end{bmatrix}
$$

---

### 6.2.32. Estructura dispersa

Cada factor afecta a pocas variables.

Por ello, el jacobiano contiene muchos bloques cero.

La Hessiana aproximada:

$$
H
=
J^T\Omega J
$$

también es dispersa.

La estructura no nula refleja la conectividad del pose graph.

---

### 6.2.33. Construcción de \(H\) y \(g\)

Gauss-Newton utiliza:

$$
H
=
J^T\Omega J
$$

$$
g
=
J^T\Omega e
$$

y resuelve:

$$
H\Delta X=-g
$$

Cada factor añade contribuciones a bloques concretos de $H$ y $g$.

---

### 6.2.34. Contribución de una arista

Para:

$$
J_{ij}
=
\begin{bmatrix}
A_{ij}&B_{ij}
\end{bmatrix}
$$

la contribución a $H$ es:

$$
\begin{bmatrix}
A_{ij}^T\Omega_{ij}A_{ij}
&
A_{ij}^T\Omega_{ij}B_{ij}\\
B_{ij}^T\Omega_{ij}A_{ij}
&
B_{ij}^T\Omega_{ij}B_{ij}
\end{bmatrix}
$$

y la contribución a $g$ es:

$$
\begin{bmatrix}
A_{ij}^T\Omega_{ij}e_{ij}\\
B_{ij}^T\Omega_{ij}e_{ij}
\end{bmatrix}
$$

---

### 6.2.35. Gauss-Newton

Gauss-Newton repite:

```text
calcular residuos

calcular jacobianos

construir H y g

resolver el incremento

actualizar las poses

recalcular el coste
```

La actualización se acepta normalmente si mejora la solución y el sistema se mantiene estable.

---

### 6.2.36. Levenberg-Marquardt

Levenberg-Marquardt modifica el sistema:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

donde $D$ puede ser la diagonal de $H$.

Un valor alto de $\lambda$ produce pasos más conservadores.

Un valor bajo aproxima Gauss-Newton.

---

### 6.2.37. Actualización local de una pose

No se recomienda actualizar una pose mediante una suma global directa.

Se utiliza un incremento local:

$$
x_i^{\mathrm{nuevo}}
=
x_i\oplus\Delta x_i
$$

o, según la convención:

$$
x_i^{\mathrm{nuevo}}
=
\Delta x_i\oplus x_i
$$

La convención debe mantenerse de forma coherente en residuos y jacobianos.

---

### 6.2.38. Redistribución del error

Un cierre de ciclo no corrige únicamente la última pose.

La optimización modifica muchas poses para repartir la inconsistencia.

```text
antes:
toda la deriva aparece en el cierre

después:
pequeñas correcciones se distribuyen
a lo largo de la trayectoria
```

Las aristas de odometría evitan cambios bruscos entre poses consecutivas.

---

### 6.2.39. Por qué no basta con mover la última pose

Mover solo la última pose podría satisfacer el cierre, pero rompería la última medición de odometría.

Ejemplo:

```text
x94 ─ x95 ─ x96
```

Si $x_{96}$ se desplaza mucho y $x_{95}$ no cambia, el residuo de:

$$
z_{95,96}
$$

aumentaría.

La solución correcta equilibra todas las aristas.

---

### 6.2.40. Trayectoria antes de optimizar

La trayectoria inicial puede mostrar:

- deformación gradual;
- error de escala;
- giro acumulado;
- separación entre inicio y final;
- cierres de ciclo incoherentes.

Aunque las poses consecutivas parezcan razonables, la forma global puede ser incorrecta.

---

### 6.2.41. Trayectoria después de optimizar

Después de optimizar:

- el cierre se satisface mejor;
- la trayectoria se aproxima a una forma global coherente;
- los residuos se reducen;
- el prior conserva el marco de referencia;
- las correcciones se distribuyen.

El resultado no debe entenderse como una verdad exacta.

Es la configuración más coherente según las mediciones y sus incertidumbres.

---

### 6.2.42. Múltiples cierres de ciclo

Un pose graph puede contener varios cierres:

```text
x0 ───────── x20

x5 ───────── x35

x18 ──────── x50
```

Cada uno añade información de largo alcance.

Los cierres compatibles refuerzan la geometría global.

Los cierres incorrectos pueden deformar todo el grafo.

---

### 6.2.43. Cierres falsos y robustez

Un falso cierre produce una medición incompatible.

Sin protección, su coste cuadrático puede dominar la optimización.

Se pueden utilizar:

- verificación geométrica;
- RANSAC;
- kernels robustos;
- switchable constraints;
- dynamic covariance scaling;
- rechazo de outliers;
- consistencia entre ciclos.

---

### 6.2.44. Errores comunes

#### Confundir pose graph con mapa completo

El pose graph representa principalmente la trayectoria y sus relaciones.

#### Utilizar posiciones sin orientación

Las mediciones relativas dependen también del giro.

#### Restar poses como vectores globales

La geometría requiere composición e inversión.

#### No fijar un prior

El sistema conserva libertad de gauge.

#### Usar un prior excesivamente fuerte sin justificarlo

Puede impedir correcciones necesarias.

#### Dar la misma confianza a todas las aristas

Odometría y cierres pueden tener incertidumbres diferentes.

#### Integrar la odometría y llamarlo optimización

La integración solo produce una estimación inicial.

#### Corregir únicamente la última pose

Se rompen restricciones consecutivas.

#### No validar los jacobianos

Un signo incorrecto puede provocar divergencia.

#### Mezclar actualización por la izquierda y por la derecha

Residuos, jacobianos y actualización deben usar la misma convención.

#### No normalizar ángulos

Pueden aparecer errores cercanos a \(2\pi\).

#### Construir matrices densas

Se desperdicia la estructura dispersa.

#### Calcular la inversa de \(H\)

Debe resolverse el sistema lineal.

#### No comprobar el descenso del coste

Una actualización puede empeorar el resultado.

#### Aceptar cierres sin verificación

Un falso cierre puede corromper todo el mapa.

#### Ignorar la escala de las unidades

Metros y radianes deben ponderarse mediante la información.

#### No diferenciar medición y predicción

La medición es fija; la predicción depende de las poses.

#### Comparar trayectorias en marcos diferentes

Antes de evaluar puede ser necesario alinearlas.

#### Interpretar un coste bajo sin revisar los factores

Un modelo incorrecto puede producir conclusiones engañosas.

#### No conservar la trayectoria inicial

La comparación antes/después es esencial para comprender el efecto de la optimización.

---

### 6.2.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `02_pose_graph_slam_basico.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/02_pose_graph_slam_basico.py)

El programa construye y optimiza un Pose Graph SLAM 2D formado por:

```text
16 poses

1 prior sobre x0

15 restricciones de odometría

1 cierre de ciclo entre x15 y x0
```

La estructura del grafo es:

```text
prior ─ x0 ─ x1 ─ x2 ─ ... ─ x14 ─ x15
          ╲___________________________╱
                     cierre
```

El ejemplo calcula:

```text
trayectoria real cerrada

odometría sesgada

trayectoria inicial con deriva

residuos de prior, odometría y cierre

jacobianos locales

jacobiano global J

matriz de información Ω

Hessiana aproximada H

gradiente g

coste total

incrementos de Levenberg-Marquardt

trayectoria optimizada

RMSE antes y después

error de cierre antes y después

rango y libertad de gauge
```

La optimización resuelve iterativamente:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

con:

$$
H=J^T\Omega J
$$

y:

$$
g=J^T\Omega e
$$

Los parámetros deterministas del ejemplo son:

```python
# ---------------------------------------------------------------------------

NUMERO_POSES = 16
EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 30
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3

SIGMAS_PRIOR = np.array([0.015, 0.015, np.deg2rad(0.35)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.085, 0.070, np.deg2rad(2.0)], dtype=float)
SIGMAS_CIERRE = np.array([0.035, 0.035, np.deg2rad(0.8)], dtype=float)

SESGO_ESCALA = 1.012
SESGO_LATERAL = 0.010
SESGO_ANGULAR_GRADOS = 0.38


```

No se utilizan números aleatorios. La trayectoria, las mediciones, la optimización y los resultados son reproducibles.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función transforma cualquier orientación al intervalo:

$$
[-\pi,\pi)
$$

Esto evita comparar como diferentes dos orientaciones equivalentes separadas por $2\pi$.

---

#### Validación de una pose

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

Cada pose se representa como:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

La función comprueba que:

- tenga tres componentes;
- todos los valores sean finitos;
- la orientación quede normalizada.

---

#### Validación de una trayectoria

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

Una trayectoria con $N$ poses debe tener forma:

$$
X\in\mathbb{R}^{N\times3}
$$

Cada fila contiene una pose completa.

---

#### Conversión de pose a matriz de $SE(2)$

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

La representación homogénea es:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

Esta matriz permite componer movimientos relativos de forma geométricamente coherente.

---

#### Conversión de matriz de $SE(2)$ a pose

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

La posición se obtiene de la última columna y la orientación mediante:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

La función también valida que la última fila sea:

$$
\begin{bmatrix}
0&0&1
\end{bmatrix}
$$

---

#### Composición de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

La composición:

$$
x_a\oplus x_b
$$

se calcula como:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

---

#### Inversión de una pose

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

Para:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

se utiliza:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Movimiento relativo

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

La transformación relativa entre dos poses es:

$$
z_{ij}
=
x_i^{-1}\oplus x_j
$$

Esta operación expresa la pose $x_j$ en el sistema de referencia de $x_i$.

---

#### Aplicación de un incremento local

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica una perturbación local por la derecha."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento"),
    )
```

La actualización utilizada por el optimizador es por la derecha:

$$
x_i^{\mathrm{nuevo}}
=
x_i\oplus\Delta x_i
$$

La misma convención se utiliza al calcular los jacobianos numéricos.

---

#### Covarianza diagonal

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

A partir de las desviaciones estándar:

$$
\sigma=
\begin{bmatrix}
\sigma_x\\
\sigma_y\\
\sigma_\theta
\end{bmatrix}
$$

se construye:

$$
\Sigma=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

El ejemplo utiliza incertidumbres diferentes para:

```text
prior

odometría

cierre de ciclo
```

---

#### Matriz de información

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

La matriz de información es:

$$
\Omega=\Sigma^{-1}
$$

Antes de invertir se comprueba que la covarianza sea:

- cuadrada;
- simétrica;
- finita;
- definida positiva.

---

#### Creación de la trayectoria real

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria cerrada suave con poses en SE(2)."""

    numero_poses = int(numero_poses)
    if numero_poses < 10:
        raise ValueError("Se requieren al menos diez poses.")

    parametro = np.linspace(0.0, 2.0 * np.pi, numero_poses, dtype=float)
    x = 4.6 * np.cos(parametro) + 0.55 * np.cos(2.0 * parametro)
    y = 3.4 * np.sin(parametro) + 0.35 * np.sin(3.0 * parametro)

    derivada_x = -4.6 * np.sin(parametro) - 1.10 * np.sin(2.0 * parametro)
    derivada_y = 3.4 * np.cos(parametro) + 1.05 * np.cos(3.0 * parametro)
    theta = np.arctan2(derivada_y, derivada_x)

    x -= x[0]
    y -= y[0]

    trayectoria = np.column_stack((x, y, theta))
    trayectoria[-1] = trayectoria[0]
    return validar_trayectoria(trayectoria, "trayectoria real")
```

La trayectoria real se genera mediante:

$$
x(s)
=
4.6\cos(s)
+
0.55\cos(2s)
$$

$$
y(s)
=
3.4\sin(s)
+
0.35\sin(3s)
$$

con:

$$
s\in[0,2\pi]
$$

La orientación sigue la tangente de la curva:

$$
\theta(s)
=
\operatorname{atan2}
\left(
\frac{dy}{ds},
\frac{dx}{ds}
\right)
$$

La curva se traslada para que la primera posición sea el origen.

La última pose se iguala exactamente con la primera:

$$
x_{15}^{\mathrm{real}}
=
x_0^{\mathrm{real}}
$$

Por ello, el robot regresa físicamente al lugar inicial.

---

#### Creación de las mediciones de odometría

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría sesgada y determinista entre poses consecutivas."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    mediciones = []
    mediciones_ideales = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.004 * np.sin(0.47 * indice)
        error_longitudinal = 0.006 * np.cos(0.31 * indice)
        error_lateral = SESGO_LATERAL + 0.005 * np.sin(0.63 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + 0.12 * np.sin(0.37 * indice)
            + 0.05 * np.cos(0.19 * indice)
        )

        medida = validar_pose(
            np.array(
                [
                    ideal[0] * escala + error_longitudinal,
                    ideal[1] + error_lateral,
                    ideal[2] + error_angular,
                ],
                dtype=float,
            ),
            f"odometría {indice - 1}-{indice}",
        )

        mediciones_ideales.append(ideal)
        mediciones.append(medida)

    return {
        "ideal": np.asarray(mediciones_ideales, dtype=float),
        "measured": np.asarray(mediciones, dtype=float),
    }
```

Primero se calcula la medición ideal:

$$
z_{i-1,i}^{\mathrm{ideal}}
=
\left(
x_{i-1}^{\mathrm{real}}
\right)^{-1}
\oplus
x_i^{\mathrm{real}}
$$

Después se añaden errores deterministas.

El factor de escala es:

$$
s_i
=
1.012
+
0.004\sin(0.47i)
$$

El error longitudinal es:

$$
e_{x,i}
=
0.006\cos(0.31i)
$$

El error lateral es:

$$
e_{y,i}
=
0.010
+
0.005\sin(0.63i)
$$

El error angular es:

$$
e_{\theta,i}
=
\operatorname{rad}
\left(
0.38
+
0.12\sin(0.37i)
+
0.05\cos(0.19i)
\right)
$$

La medición resultante es:

$$
\tilde z_{i-1,i}
=
\begin{bmatrix}
s_i\Delta x_i+e_{x,i}\\
\Delta y_i+e_{y,i}\\
\Delta\theta_i+e_{\theta,i}
\end{bmatrix}
$$

La función conserva tanto las mediciones ideales como las medidas.

---

#### Integración de la odometría

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de mediciones relativas."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")

    poses = [pose_inicial.copy()]
    for medicion in mediciones:
        poses.append(componer_poses_se2(poses[-1], medicion))
    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

La trayectoria inicial se obtiene mediante:

$$
x_i^{(0)}
=
x_{i-1}^{(0)}
\oplus
\tilde z_{i-1,i}
$$

La primera pose se fija a la pose real inicial:

$$
x_0^{(0)}
=
x_0^{\mathrm{real}}
$$

Aunque cada medición contiene un error pequeño, la composición sucesiva produce deriva.

---

#### Creación del Pose Graph SLAM

```python
def crear_pose_graph():
    """Crea un pose graph 2D con prior, odometría y cierre de ciclo."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    estimacion_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)
    cov_loop = crear_covarianza_diagonal(SIGMAS_CIERRE)

    graph = nx.Graph()

    for indice, (pose_real, pose_inicial) in enumerate(
        zip(trayectoria_real, estimacion_inicial)
    ):
        graph.add_node(
            f"x{indice}",
            index=indice,
            node_type="pose",
            dimension=3,
            true_pose=pose_real.copy(),
            initial_estimate=pose_inicial.copy(),
            estimate=pose_inicial.copy(),
            is_prior=indice == 0,
        )

    factor_order = []

    for indice, medicion in enumerate(odometria["measured"], start=1):
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=nombre,
            factor_type="odometry",
            variables=(f"x{indice - 1}", f"x{indice}"),
            measurement=medicion.copy(),
            true_measurement=odometria["ideal"][indice - 1].copy(),
            covariance=cov_odom.copy(),
            information=calcular_matriz_informacion(cov_odom),
        )
        factor_order.append(nombre)

    # Las poses x15 y x0 corresponden al mismo lugar físico.
    loop_measurement = validar_pose(
        np.array([0.018, -0.012, np.deg2rad(0.18)], dtype=float),
        "medición de cierre",
    )
    graph.add_edge(
        "x15",
        "x0",
        factor_name="loop_15_0",
        factor_type="loop_closure",
        variables=("x15", "x0"),
        measurement=loop_measurement,
        true_measurement=np.zeros(3, dtype=float),
        covariance=cov_loop.copy(),
        information=calcular_matriz_informacion(cov_loop),
    )
    factor_order.append("loop_15_0")

    prior = {
        "factor_name": "prior_x0",
        "factor_type": "prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior.copy(),
        "information": calcular_matriz_informacion(cov_prior),
    }

    graph.graph.update(
        {
            "prior": prior,
            "variable_order": [f"x{i}" for i in range(len(trayectoria_real))],
            "factor_order": factor_order,
            "state_dimension": 3 * len(trayectoria_real),
            "residual_dimension": 3 * (1 + len(factor_order)),
            "reference_frame": "x0",
            "description": "Pose Graph SLAM 2D con prior, odometría y cierre",
        }
    )

    return graph
```

Esta es la función que construye el grafo completo.

#### Nodos

Cada nodo almacena:

```text
index

node_type = pose

dimension = 3

true_pose

initial_estimate

estimate

is_prior
```

Los nombres son:

```text
x0
x1
x2
...
x15
```

#### Restricciones de odometría

Se crean quince aristas consecutivas:

```text
odom_0_1
odom_1_2
...
odom_14_15
```

Cada una almacena:

```text
factor_name

factor_type = odometry

variables

measurement

true_measurement

covariance

information
```

#### Cierre de ciclo

Las poses `x15` y `x0` corresponden al mismo lugar físico.

La medición del cierre es:

$$
z_{15,0}
=
\begin{bmatrix}
0.018\\
-0.012\\
0.18^\circ
\end{bmatrix}
$$

La arista se almacena como:

```text
loop_15_0:
x15, x0
```

#### Prior

El prior se aplica sobre:

```text
x0
```

Su medición es la primera pose real.

#### Dimensiones globales

Con dieciséis poses:

$$
\dim(X)
=
16\cdot3
=
48
$$

Existen diecisiete factores:

```text
1 prior

15 odometrías

1 cierre
```

Por tanto:

$$
\dim(e)
=
17\cdot3
=
51
$$

---

#### Extracción de estimaciones

```python
def obtener_estimaciones(graph, atributo="estimate"):
    """Extrae las poses en el orden global del estado."""

    poses = []
    for nombre in graph.graph["variable_order"]:
        poses.append(validar_pose(graph.nodes[nombre][atributo], nombre))
    return np.asarray(poses, dtype=float)
```

La función recorre las variables en el orden global:

```text
x0, x1, ..., x15
```

Puede extraer:

```text
true_pose

initial_estimate

estimate
```

---

#### Actualización de las estimaciones del grafo

```python
def actualizar_estimaciones_grafo(graph, poses):
    """Copia una trayectoria al atributo estimate de cada nodo."""

    poses = validar_trayectoria(poses, "poses")
    if len(poses) != len(graph.graph["variable_order"]):
        raise ValueError("El número de poses no coincide con el grafo.")

    for nombre, pose in zip(graph.graph["variable_order"], poses):
        graph.nodes[nombre]["estimate"] = pose.copy()
```

Después de la optimización, cada pose final se copia al atributo:

```text
estimate
```

El grafo conserva simultáneamente:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada
```

---

#### Recuperación de un factor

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

Los factores se recuperan mediante nombres estables.

El prior se almacena en los metadatos del grafo.

Las restricciones binarias se recuperan recorriendo las aristas y comparando:

```text
factor_name
```

---

#### Residuo del prior

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el error geométrico de un prior."""

    return calcular_movimiento_relativo(medicion, pose)
```

El error del prior es:

$$
e_0
=
z_0^{-1}\oplus x_0
$$

Depende únicamente de la primera pose.

---

#### Predicción relativa

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Predice la medición relativa entre dos poses."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

La medición predicha entre dos poses actuales es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

---

#### Residuo relativo

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z⁻¹ ⊕ (x_i⁻¹ ⊕ x_j)."""

    prediccion = calcular_prediccion_relativa(pose_origen, pose_destino)
    return calcular_movimiento_relativo(medicion, prediccion)
```

La medición se compara con la predicción:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

Si la restricción se satisface:

$$
e_{ij}\approx0
$$

---

#### Residuo de cualquier factor

```python
def calcular_residuo_factor(graph, factor_name, poses):
    """Calcula el residuo de un prior, odometría o cierre de ciclo."""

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

La función distingue:

```text
prior:
una variable

odometría:
dos poses consecutivas

cierre de ciclo:
dos poses alejadas temporalmente
```

Los residuos iniciales de las odometrías son prácticamente cero porque la trayectoria inicial se construye integrando exactamente esas mediciones.

La gran inconsistencia inicial aparece en el cierre de ciclo.

| Factor | Tipo | Variables | Traslación inicial | Ángulo inicial | Traslación final | Ángulo final |
|---|---|---|---:|---:|---:|---:|
| `prior_x0` | `prior` | `x0` | `0.000000000 m` | `0.000000000°` | `0.000000000 m` | `0.000000001°` |
| `odom_0_1` | `odometry` | `x0`, `x1` | `0.000000000 m` | `0.000000000°` | `0.002249254 m` | `0.284055145°` |
| `odom_1_2` | `odometry` | `x1`, `x2` | `0.000000000 m` | `0.000000000°` | `0.001863548 m` | `0.330801580°` |
| `odom_2_3` | `odometry` | `x2`, `x3` | `0.000000000 m` | `0.000000000°` | `0.001895557 m` | `0.386260442°` |
| `odom_3_4` | `odometry` | `x3`, `x4` | `0.000000000 m` | `0.000000000°` | `0.001917627 m` | `0.438663763°` |
| `odom_4_5` | `odometry` | `x4`, `x5` | `0.000000000 m` | `0.000000000°` | `0.002049677 m` | `0.478719843°` |
| `odom_5_6` | `odometry` | `x5`, `x6` | `0.000000000 m` | `0.000000000°` | `0.002642358 m` | `0.500484448°` |
| `odom_6_7` | `odometry` | `x6`, `x7` | `0.000000000 m` | `0.000000000°` | `0.002728432 m` | `0.503537676°` |
| `odom_7_8` | `odometry` | `x7`, `x8` | `0.000000000 m` | `0.000000000°` | `0.002647572 m` | `0.492557750°` |
| `odom_8_9` | `odometry` | `x8`, `x9` | `0.000000000 m` | `0.000000000°` | `0.002300760 m` | `0.472479993°` |
| `odom_9_10` | `odometry` | `x9`, `x10` | `0.000000000 m` | `0.000000000°` | `0.001857087 m` | `0.443480803°` |
| `odom_10_11` | `odometry` | `x10`, `x11` | `0.000000000 m` | `0.000000000°` | `0.001906572 m` | `0.402516791°` |
| `odom_11_12` | `odometry` | `x11`, `x12` | `0.000000000 m` | `0.000000000°` | `0.001928010 m` | `0.350805654°` |
| `odom_12_13` | `odometry` | `x12`, `x13` | `0.000000000 m` | `0.000000000°` | `0.002112694 m` | `0.299250532°` |
| `odom_13_14` | `odometry` | `x13`, `x14` | `0.000000000 m` | `0.000000000°` | `0.002595867 m` | `0.264565346°` |
| `odom_14_15` | `odometry` | `x14`, `x15` | `0.000000000 m` | `0.000000000°` | `0.002703302 m` | `0.259105602°` |
| `loop_15_0` | `loop_closure` | `x15`, `x0` | `0.639933439 m` | `5.948708697°` | `0.000464203 m` | `0.041423329°` |

La optimización sacrifica ligeramente la satisfacción exacta de algunas odometrías para reducir de forma drástica el cierre y el coste global.

---

#### Jacobianos locales numéricos

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    poses,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula bloques jacobianos con diferencias centrales."""

    poses = validar_trayectoria(poses, "poses")
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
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
                poses[indice_pose], delta
            )
            poses_menos[indice_pose] = aplicar_incremento_local(
                poses[indice_pose], -delta
            )

            residuo_mas = calcular_residuo_factor(
                graph, factor_name, poses_mas
            )
            residuo_menos = calcular_residuo_factor(
                graph, factor_name, poses_menos
            )

            diferencia = residuo_mas - residuo_menos
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

Los bloques se calculan mediante diferencias centrales:

$$
\frac{\partial e}{\partial\Delta x_{i,k}}
\approx
\frac{
e(x_i\oplus\varepsilon_k)
-
e(x_i\oplus(-\varepsilon_k))
}{
2\varepsilon
}
$$

con:

$$
\varepsilon=10^{-7}
$$

Para un prior se obtiene un bloque:

$$
J_0
\in
\mathbb{R}^{3\times3}
$$

Para una arista binaria se obtienen dos:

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
{\partial\Delta x_j}
$$

---

#### Ensamblaje del sistema global

```python
def ensamblar_sistema(graph, poses, incluir_prior=True):
    """Ensambla e, J, Omega, H, g y el coste global."""

    poses = validar_trayectoria(poses, "poses")
    orden_variables = graph.graph["variable_order"]
    factores = list(graph.graph["factor_order"])
    if incluir_prior:
        factores = ["prior_x0"] + factores

    numero_filas = 3 * len(factores)
    numero_columnas = 3 * len(orden_variables)

    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion = np.zeros((numero_filas, numero_filas), dtype=float)

    indices = {
        nombre: indice
        for indice, nombre in enumerate(orden_variables)
    }
    factor_slices = {}

    for indice_factor, factor_name in enumerate(factores):
        filas = slice(3 * indice_factor, 3 * indice_factor + 3)
        factor = obtener_factor(graph, factor_name)
        residual[filas] = calcular_residuo_factor(graph, factor_name, poses)
        informacion[filas, filas] = factor["information"]

        bloques = calcular_jacobianos_locales_numericos(
            graph, factor_name, poses
        )
        for variable, bloque in bloques.items():
            columna = 3 * indices[variable]
            jacobiano[filas, columna : columna + 3] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion @ jacobiano
    gradiente = jacobiano.T @ informacion @ residual
    coste = 0.5 * float(residual.T @ informacion @ residual)

    return {
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
    }
```

La función construye:

$$
e\in\mathbb{R}^{51}
$$

$$
J\in\mathbb{R}^{51\times48}
$$

$$
\Omega\in\mathbb{R}^{51\times51}
$$

$$
H\in\mathbb{R}^{48\times48}
$$

$$
g\in\mathbb{R}^{48}
$$

Cada factor ocupa tres filas.

Cada pose ocupa tres columnas.

El prior introduce un bloque no nulo.

Cada odometría o cierre introduce dos bloques no nulos.

Después se calculan:

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

y:

$$
F(X)
=
\frac{1}{2}
e^T\Omega e
$$

El coste inicial es:


$$
F(X^{(0)})
=
194.795099744932
$$

El coste final es:


$$
F(X^*)
=
0.312613755810
$$

---

#### Cálculo directo del coste

```python
def calcular_coste_total(graph, poses):
    """Calcula el coste ponderado del pose graph."""

    return float(ensamblar_sistema(graph, poses)["cost"])
```

Esta función vuelve a ensamblar el sistema para una trayectoria candidata y devuelve únicamente su coste.

Se utiliza para decidir si un paso de Levenberg-Marquardt debe aceptarse.

---

#### Aplicación del incremento global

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

El vector global se divide en bloques:

$$
\Delta X
=
\begin{bmatrix}
\Delta x_0\\
\Delta x_1\\
\vdots\\
\Delta x_{15}
\end{bmatrix}
$$

Cada bloque tiene tres componentes.

La actualización se aplica pose a pose:

$$
x_i
\leftarrow
x_i\oplus\Delta x_i
$$

---

#### Error del cierre de ciclo

```python
def calcular_error_cierre(graph, poses):
    """Calcula el residuo y las magnitudes del cierre de ciclo."""

    residuo = calcular_residuo_factor(graph, "loop_15_0", poses)
    return {
        "residual": residuo,
        "translation": float(np.linalg.norm(residuo[:2])),
        "orientation_deg": float(np.rad2deg(abs(residuo[2]))),
    }
```

El cierre se evalúa mediante el residuo de:

```text
loop_15_0
```

La magnitud traslacional es:

$$
e_{\mathrm{loop}}^{\mathrm{trans}}
=
\left\|
e_{\mathrm{loop},xy}
\right\|_2
$$

La magnitud angular se expresa en grados.

Inicialmente:


```text
error traslacional:
0.639933439 m

error angular:
5.948708697°
```

Después de optimizar:


```text
error traslacional:
0.000464203 m

error angular:
0.041423329°
```

---

#### Métricas de trayectoria

```python
def calcular_metricas_trayectoria(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación respecto a ground truth."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2], axis=1
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2], trayectoria[:, 2]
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

El error de posición de cada pose es:

$$
e_{p,i}
=
\left\|
p_i-p_i^{\mathrm{real}}
\right\|_2
$$

El RMSE de posición es:

$$
\operatorname{RMSE}_p
=
\sqrt{
\frac{1}{N}
\sum_i
e_{p,i}^2
}
$$

El MAE es:

$$
\operatorname{MAE}_p
=
\frac{1}{N}
\sum_i
e_{p,i}
$$

El error angular es:

$$
e_{\theta,i}
=
\operatorname{wrap}
\left(
\theta_i-\theta_i^{\mathrm{real}}
\right)
$$

La comparación es:

| Métrica | Antes | Después |
|---|---:|---:|
| RMSE de posición | `0.298279615 m` | `0.109646409 m` |
| MAE de posición | `0.245569969 m` | `0.096297543 m` |
| Error máximo de posición | `0.621245578 m` | `0.164573612 m` |
| RMSE angular | `3.802989299°` | `0.396951040°` |
| Error angular máximo | `5.768708697°` | `0.651104644°` |

---

#### Evolución de algunas poses

| Pose | Posición real | Posición inicial | Posición optimizada | Error inicial | Error final |
|---:|---|---|---|---:|---:|
| `0` | `(0.0000, 0.0000)` | `(0.0000, 0.0000)` | `(0.0000, -0.0000)` | `0.000000 m` | `0.000000 m` |
| `3` | `(-4.1735, 3.0279)` | `(-4.2696, 3.0211)` | `(-4.2626, 3.0455)` | `0.096319 m` | `0.090810 m` |
| `6` | `(-8.7015, 2.3313)` | `(-8.8312, 2.1400)` | `(-8.8524, 2.2657)` | `0.231122 m` | `0.164574 m` |
| `9` | `(-8.7015, -2.3313)` | `(-8.5360, -2.5392)` | `(-8.7966, -2.4381)` | `0.265770 m` | `0.142914 m` |
| `12` | `(-4.1735, -3.0279)` | `(-3.9392, -2.8365)` | `(-4.2320, -3.0936)` | `0.302482 m` | `0.087968 m` |
| `15` | `(0.0000, 0.0000)` | `(-0.0306, 0.6205)` | `(-0.0119, -0.0175)` | `0.621246 m` | `0.021202 m` |

La corrección no se concentra únicamente en `x15`.

Todas las poses pueden cambiar para equilibrar:

```text
prior

odometría

cierre de ciclo
```

---

#### Rango y libertad de gauge

```python
def analizar_rango_y_gauge(graph, poses):
    """Compara el rango del jacobiano con y sin prior."""

    con_prior = ensamblar_sistema(graph, poses, incluir_prior=True)["jacobian"]
    sin_prior = ensamblar_sistema(graph, poses, incluir_prior=False)["jacobian"]

    rango_con = int(np.linalg.matrix_rank(con_prior, tol=1e-7))
    rango_sin = int(np.linalg.matrix_rank(sin_prior, tol=1e-7))
    dimension = con_prior.shape[1]

    return {
        "with_prior": {
            "rank": rango_con,
            "nullity": dimension - rango_con,
            "shape": con_prior.shape,
        },
        "without_prior": {
            "rank": rango_sin,
            "nullity": dimension - rango_sin,
            "shape": sin_prior.shape,
        },
    }
```

Sin prior, el pose graph contiene únicamente relaciones relativas.

En 2D permanecen tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

Los resultados son:

| Sistema | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(48, 48)` | `45` | `3` |
| Con prior | `(51, 48)` | `48` | `0` |

El prior elimina la indeterminación y permite resolver un sistema de rango completo.

---

#### Resolución del incremento de Levenberg-Marquardt

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)

    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene una dimensión incorrecta.")
    if not np.isfinite(damping) or damping <= 0.0:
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

El sistema amortiguado es:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

La diagonal se construye como:

$$
D=
\operatorname{diag}
\left(
\max(H_{11},1),
\ldots,
\max(H_{nn},1)
\right)
$$

Primero se intenta una resolución directa.

Si falla, se utiliza mínimos cuadrados.

No se calcula explícitamente la inversa de la Hessiana.

---

#### Optimización del pose graph

```python
def optimizar_pose_graph(
    graph,
    poses_iniciales,
    max_iteraciones=MAX_ITERACIONES,
):
    """Optimiza el pose graph con Levenberg-Marquardt determinista."""

    poses = validar_trayectoria(poses_iniciales, "poses iniciales")
    damping = LAMBDA_INICIAL
    history = []
    converged = False

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, poses)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))

        aceptado = False
        mejor_intento = None

        for intento in range(10):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(poses, incremento)
            coste_candidato = calcular_coste_total(graph, candidato)

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "poses_before": poses.copy(),
                "poses_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": coste_candidato < coste_antes,
            }

            if coste_candidato < coste_antes:
                poses = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se llegó a evaluar ningún paso de optimización.")

        coste_despues = calcular_coste_total(graph, poses)
        metricas_actuales = calcular_metricas_trayectoria(
            obtener_estimaciones(graph, "true_pose"), poses
        )
        cierre_actual = calcular_error_cierre(graph, poses)

        mejor_intento.update(
            {
                "poses_after": poses.copy(),
                "cost_after": coste_despues,
                "accepted": aceptado,
                "damping_after": damping,
                "rmse_after": metricas_actuales["position_rmse"],
                "closure_after": cierre_actual["translation"],
                "closure_angle_after_deg": cierre_actual["orientation_deg"],
            }
        )
        history.append(mejor_intento)

        if not aceptado:
            break

        mejora_relativa = (coste_antes - coste_despues) / max(coste_antes, 1.0)
        if mejor_intento["step_norm"] < TOLERANCIA_INCREMENTO:
            converged = True
            break
        if mejora_relativa < TOLERANCIA_COSTE_RELATIVO:
            converged = True
            break

    sistema_final = ensamblar_sistema(graph, poses)
    return {
        "initial_poses": validar_trayectoria(poses_iniciales),
        "optimized_poses": poses,
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": sistema_final,
    }
```

El optimizador sigue este proceso:

```text
1. ensamblar e, J, Ω, H y g

2. resolver un incremento amortiguado

3. aplicar el incremento a todas las poses

4. calcular el coste candidato

5. aceptar si el coste disminuye

6. reducir λ después de aceptar

7. aumentar λ después de rechazar

8. comprobar convergencia
```

Cuando un paso es aceptado:

$$
\lambda
\leftarrow
\max(0.32\lambda,10^{-10})
$$

Cuando se rechaza:

$$
\lambda
\leftarrow
\min(8\lambda,10^{12})
$$

La optimización converge en:


```text
5 iteraciones
```

La historia completa es:

| Iteración | Coste antes | Coste después | RMSE después | Cierre después | $\lambda$ | $\lVert\Delta X\rVert$ | Aceptada |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| `1` | `194.795099744932` | `2.101338917831` | `0.118170528 m` | `0.065967556 m` | `0.001` | `1.19330551243` | `sí` |
| `2` | `2.101338917831` | `0.312714506778` | `0.110697842 m` | `0.000448585 m` | `0.00032` | `0.193718882466` | `sí` |
| `3` | `0.312714506778` | `0.312613836296` | `0.109683725 m` | `0.000463821 m` | `0.0001024` | `0.0117670247449` | `sí` |
| `4` | `0.312613836296` | `0.312613755818` | `0.109646792 m` | `0.000464199 m` | `3.2768e-05` | `0.00035305318281` | `sí` |
| `5` | `0.312613755818` | `0.312613755810` | `0.109646409 m` | `0.000464203 m` | `1.048576e-05` | `3.61081675186e-06` | `sí` |

La primera iteración produce la mayor corrección.

Las iteraciones posteriores refinan la solución hasta que la mejora relativa o la norma del incremento se vuelven muy pequeñas.

---

#### Construcción del resultado completo

```python
def crear_resultado_pose_graph_slam():
    """Construye, optimiza y analiza el ejemplo completo."""

    graph = crear_pose_graph()
    poses_reales = obtener_estimaciones(graph, "true_pose")
    poses_iniciales = obtener_estimaciones(graph, "initial_estimate")

    sistema_inicial = ensamblar_sistema(graph, poses_iniciales)
    metricas_iniciales = calcular_metricas_trayectoria(
        poses_reales, poses_iniciales
    )
    cierre_inicial = calcular_error_cierre(graph, poses_iniciales)

    optimizacion = optimizar_pose_graph(graph, poses_iniciales)
    poses_optimizadas = optimizacion["optimized_poses"]
    actualizar_estimaciones_grafo(graph, poses_optimizadas)

    sistema_final = optimizacion["final_system"]
    metricas_finales = calcular_metricas_trayectoria(
        poses_reales, poses_optimizadas
    )
    cierre_final = calcular_error_cierre(graph, poses_optimizadas)
    gauge = analizar_rango_y_gauge(graph, poses_optimizadas)

    return {
        "graph": graph,
        "true_trajectory": poses_reales,
        "initial_trajectory": poses_iniciales,
        "optimized_trajectory": poses_optimizadas,
        "initial_system": sistema_inicial,
        "final_system": sistema_final,
        "initial_metrics": metricas_iniciales,
        "final_metrics": metricas_finales,
        "initial_closure": cierre_inicial,
        "final_closure": cierre_final,
        "optimization": optimizacion,
        "gauge": gauge,
    }
```

Esta función coordina todo el apartado:

```text
crear el pose graph

extraer trayectoria real

extraer trayectoria inicial

calcular sistema y métricas iniciales

optimizar

actualizar el grafo

calcular sistema y métricas finales

analizar gauge
```

El resultado conserva todos los datos necesarios para estudiar y reproducir la optimización.

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    visible_pose_count=0,
    visible_odometry_count=0,
    show_prior=False,
    show_loop=False,
    show_true=True,
    show_initial=False,
    show_current=False,
    current_poses=None,
    iteration=None,
    cost=None,
    rmse=None,
    closure_error=None,
    damping=None,
    step_norm=None,
    accepted=None,
    show_cost_history=False,
    show_connections=False,
):
    """Crea un estado autocontenido para el visualizador."""

    return {
        "phase": str(phase),
        "message": str(message),
        "visible_pose_count": int(visible_pose_count),
        "visible_odometry_count": int(visible_odometry_count),
        "show_prior": bool(show_prior),
        "show_loop": bool(show_loop),
        "show_true": bool(show_true),
        "show_initial": bool(show_initial),
        "show_current": bool(show_current),
        "current_poses": (
            None
            if current_poses is None
            else np.asarray(current_poses, dtype=float).copy()
        ),
        "iteration": None if iteration is None else int(iteration),
        "cost": None if cost is None else float(cost),
        "rmse": None if rmse is None else float(rmse),
        "closure_error": (
            None if closure_error is None else float(closure_error)
        ),
        "damping": None if damping is None else float(damping),
        "step_norm": None if step_norm is None else float(step_norm),
        "accepted": accepted,
        "show_cost_history": bool(show_cost_history),
        "show_connections": bool(show_connections),
    }
```

Cada estado almacena:

```text
fase

mensaje

poses visibles

odometrías visibles

prior visible

cierre visible

trayectoria real

trayectoria inicial

trayectoria actual

iteración

coste

RMSE

error de cierre

damping

norma del paso

aceptación

historial de coste
```

La función prepara los datos, pero no realiza el dibujo.

---

#### Interpolación de trayectorias

```python
def interpolar_trayectorias(origen, destino, alpha):
    """Interpola posiciones y orientaciones por el camino angular corto."""

    origen = validar_trayectoria(origen, "origen")
    destino = validar_trayectoria(destino, "destino")
    alpha = float(alpha)
    if origen.shape != destino.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer a [0, 1].")

    resultado = (1.0 - alpha) * origen + alpha * destino
    for indice in range(len(resultado)):
        diferencia = normalizar_angulo(destino[indice, 2] - origen[indice, 2])
        resultado[indice, 2] = normalizar_angulo(
            origen[indice, 2] + alpha * diferencia
        )
    return resultado
```

Entre dos iteraciones se generan estados intermedios.

Las posiciones se interpolan linealmente.

Las orientaciones siguen el camino angular más corto:

$$
\theta(\alpha)
=
\operatorname{wrap}
\left(
\theta_a
+
\alpha
\operatorname{wrap}
(
\theta_b-\theta_a
)
\right)
$$

con:

$$
\alpha\in[0,1]
$$

Esto permite observar el movimiento progresivo de todas las poses.

---

#### Secuencia completa de estados

```python
def crear_estados_animacion(resultado):
    """Crea una secuencia completa de Pose Graph SLAM."""

    graph = resultado["graph"]
    inicial = resultado["initial_trajectory"]
    optimizada = resultado["optimized_trajectory"]
    numero_poses = len(inicial)
    numero_odometrias = numero_poses - 1
    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Pose Graph SLAM representa poses como vértices y mediciones como aristas.",
        repeat=3,
        show_true=True,
    )

    for count in range(1, numero_poses + 1):
        add(
            "build_poses",
            "Se crean las poses que formarán el estado del problema.",
            visible_pose_count=count,
            show_true=True,
            show_initial=True,
        )

    add(
        "prior",
        "El prior fija x0 y elimina la libertad global de gauge.",
        repeat=4,
        visible_pose_count=numero_poses,
        show_true=True,
        show_initial=True,
        show_prior=True,
    )

    for count in range(1, numero_odometrias + 1):
        add(
            "odometry",
            "La odometría añade restricciones entre poses consecutivas.",
            visible_pose_count=numero_poses,
            visible_odometry_count=count,
            show_true=True,
            show_initial=True,
            show_prior=True,
        )

    add(
        "drift",
        "La cadena es localmente coherente, pero la trayectoria acumula deriva.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        current_poses=inicial,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
    )

    add(
        "loop_closure",
        "El cierre de ciclo conecta la última pose con el lugar inicial.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_loop=True,
        current_poses=inicial,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
    )

    cost_history = [resultado["initial_system"]["cost"]]

    for entry in resultado["optimization"]["history"]:
        antes = entry["poses_before"]
        despues = entry["poses_after"]
        for alpha in (0.0, 0.25, 0.50, 0.75, 1.0):
            poses_interpoladas = interpolar_trayectorias(antes, despues, alpha)
            coste_interp = calcular_coste_total(graph, poses_interpoladas)
            metricas_interp = calcular_metricas_trayectoria(
                resultado["true_trajectory"], poses_interpoladas
            )
            cierre_interp = calcular_error_cierre(graph, poses_interpoladas)

            add(
                "optimization",
                "Todas las poses se corrigen conjuntamente para reducir el coste.",
                visible_pose_count=numero_poses,
                visible_odometry_count=numero_odometrias,
                show_true=True,
                show_initial=True,
                show_current=True,
                show_prior=True,
                show_loop=True,
                current_poses=poses_interpoladas,
                iteration=entry["iteration"] + 1,
                cost=coste_interp,
                rmse=metricas_interp["position_rmse"],
                closure_error=cierre_interp["translation"],
                damping=entry["damping"],
                step_norm=entry["step_norm"],
                accepted=entry["accepted"],
                show_cost_history=True,
            )

        cost_history.append(entry["cost_after"])

    add(
        "comparison",
        "La optimización reduce el coste, el RMSE y el error de cierre.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_current=True,
        show_prior=True,
        show_loop=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        show_cost_history=True,
    )

    add(
        "summary",
        "La odometría aporta continuidad local; el cierre y el prior permiten coherencia global.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_current=True,
        show_prior=True,
        show_loop=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        show_cost_history=True,
        show_connections=True,
    )

    for step, state in enumerate(states, start=1):
        state["step"] = step
        state["total_steps"] = len(states)
        state["cost_history"] = list(cost_history)

    return states
```

La secuencia muestra:

1. el concepto de Pose Graph SLAM;
2. la aparición de las dieciséis poses;
3. el prior sobre `x0`;
4. las quince aristas de odometría;
5. la trayectoria inicial con deriva;
6. la incorporación del cierre;
7. las cinco iteraciones de optimización;
8. estados interpolados dentro de cada iteración;
9. la comparación antes y después;
10. el resumen final.

La demostración contiene:


```text
82 estados
```

El vídeo puede mostrar de forma continua que la optimización mueve el conjunto de poses y no solo el último vértice.

---

#### Validación de la estructura del grafo

```python
def validar_grafo(graph):
    """Comprueba la estructura del pose graph."""

    if graph.number_of_nodes() != NUMERO_POSES:
        raise ValueError("Debe existir un nodo por pose.")
    if graph.number_of_edges() != NUMERO_POSES:
        raise ValueError("Deben existir 15 odometrías y un cierre de ciclo.")
    if not nx.is_connected(graph):
        raise ValueError("El pose graph debe ser conectado.")
    if "prior" not in graph.graph:
        raise ValueError("Debe existir un prior.")

    odometrias = 0
    cierres = 0
    for _, _, datos in graph.edges(data=True):
        if datos["factor_type"] == "odometry":
            odometrias += 1
        elif datos["factor_type"] == "loop_closure":
            cierres += 1

        covarianza = datos["covariance"]
        informacion = datos["information"]
        if not np.allclose(covarianza @ informacion, np.eye(3), atol=1e-10):
            raise ValueError("Covarianza e información no son inversas.")

    if odometrias != NUMERO_POSES - 1:
        raise ValueError("Falta alguna restricción de odometría.")
    if cierres != 1:
        raise ValueError("Debe existir exactamente un cierre de ciclo.")
```

La validación exige:

```text
16 nodos

16 aristas binarias

15 odometrías

1 cierre de ciclo

1 prior

grafo conectado
```

También comprueba:

$$
\Sigma_k\Omega_k
\approx
I
$$

para todas las restricciones binarias.

---

#### Validación del sistema

```python
def validar_sistema(graph, poses):
    """Valida dimensiones, simetría, ensamblaje y gauge."""

    sistema = ensamblar_sistema(graph, poses)
    dimension_estado = 3 * NUMERO_POSES
    dimension_residuo = 3 * (1 + graph.number_of_edges())

    if sistema["jacobian"].shape != (dimension_residuo, dimension_estado):
        raise ValueError("El jacobiano tiene una dimensión incorrecta.")
    if sistema["hessian"].shape != (dimension_estado, dimension_estado):
        raise ValueError("La Hessiana tiene una dimensión incorrecta.")
    if not np.allclose(sistema["hessian"], sistema["hessian"].T, atol=1e-8):
        raise ValueError("La Hessiana debe ser simétrica.")
    if not np.allclose(
        sistema["hessian"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["jacobian"],
        atol=1e-8,
    ):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(
        sistema["gradient"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["residual"],
        atol=1e-8,
    ):
        raise ValueError("g no coincide con JᵀΩe.")

    gauge = analizar_rango_y_gauge(graph, poses)
    if gauge["without_prior"]["nullity"] != 3:
        raise ValueError("Sin prior deben quedar tres libertades de gauge.")
    if gauge["with_prior"]["nullity"] != 0:
        raise ValueError("Con prior el sistema debe tener rango completo.")
```

Las dimensiones comprobadas son:

$$
J\in\mathbb{R}^{51\times48}
$$

$$
H\in\mathbb{R}^{48\times48}
$$

También se valida:

$$
H=H^T
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

y:

```text
sin prior:
nulidad = 3

con prior:
nulidad = 0
```

---

#### Validación de la optimización

```python
def validar_optimizacion(resultado):
    """Comprueba que la optimización mejora el pose graph."""

    coste_inicial = resultado["initial_system"]["cost"]
    coste_final = resultado["final_system"]["cost"]
    rmse_inicial = resultado["initial_metrics"]["position_rmse"]
    rmse_final = resultado["final_metrics"]["position_rmse"]
    cierre_inicial = resultado["initial_closure"]["translation"]
    cierre_final = resultado["final_closure"]["translation"]

    if not coste_final < coste_inicial:
        raise ValueError("El coste final debe ser menor que el inicial.")
    if not rmse_final < rmse_inicial:
        raise ValueError("El RMSE final debe ser menor que el inicial.")
    if not cierre_final < cierre_inicial:
        raise ValueError("El error de cierre debe reducirse.")
    if coste_final > 0.25 * coste_inicial:
        raise ValueError("La reducción de coste debe ser claramente visible.")
    if cierre_final > 0.25 * cierre_inicial:
        raise ValueError("El cierre final debe mejorar de forma clara.")

    history = resultado["optimization"]["history"]
    if not history:
        raise ValueError("La optimización debe realizar al menos una iteración.")
    accepted_costs = [entry["cost_after"] for entry in history if entry["accepted"]]
    if any(b >= a for a, b in zip(accepted_costs, accepted_costs[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

La optimización debe satisfacer:

$$
F_{\mathrm{final}}
<
F_{\mathrm{inicial}}
$$

$$
\operatorname{RMSE}_{\mathrm{final}}
<
\operatorname{RMSE}_{\mathrm{inicial}}
$$

$$
e_{\mathrm{cierre}}^{\mathrm{final}}
<
e_{\mathrm{cierre}}^{\mathrm{inicial}}
$$

Además, los costes de todos los pasos aceptados deben disminuir estrictamente.

---

#### Validación completa

```python
def validar_resultados(resultado, states):
    """Ejecuta todas las validaciones matemáticas y didácticas."""

    validar_grafo(resultado["graph"])
    validar_sistema(resultado["graph"], resultado["optimized_trajectory"])
    validar_optimizacion(resultado)

    if len(states) < 60:
        raise ValueError("La animación debe contener al menos sesenta estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1]["show_initial"] or not states[-1]["show_current"]:
        raise ValueError("El estado final debe comparar antes y después.")
    if not states[-1]["show_loop"] or not states[-1]["show_prior"]:
        raise ValueError("El estado final debe mostrar prior y cierre.")

    inicial = resultado["initial_metrics"]
    final = resultado["final_metrics"]
    gauge = resultado["gauge"]

    return {
        "pose_count": resultado["graph"].number_of_nodes(),
        "odometry_count": NUMERO_POSES - 1,
        "loop_count": 1,
        "factor_count": 1 + resultado["graph"].number_of_edges(),
        "state_count": len(states),
        "iterations": resultado["optimization"]["iterations"],
        "converged": resultado["optimization"]["converged"],
        "initial_cost": resultado["initial_system"]["cost"],
        "final_cost": resultado["final_system"]["cost"],
        "initial_rmse": inicial["position_rmse"],
        "final_rmse": final["position_rmse"],
        "initial_closure": resultado["initial_closure"]["translation"],
        "final_closure": resultado["final_closure"]["translation"],
        "initial_angle_rmse_deg": inicial["orientation_rmse_deg"],
        "final_angle_rmse_deg": final["orientation_rmse_deg"],
        "rank_without_prior": gauge["without_prior"]["rank"],
        "nullity_without_prior": gauge["without_prior"]["nullity"],
        "rank_with_prior": gauge["with_prior"]["rank"],
        "nullity_with_prior": gauge["with_prior"]["nullity"],
        "jacobian_shape": resultado["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_system"]["hessian"].shape,
    }
```

La validación final comprueba simultáneamente:

- estructura del grafo;
- dimensiones del sistema;
- ensamblaje matricial;
- gauge;
- reducción del coste;
- reducción del RMSE;
- reducción del cierre;
- historia de iteraciones;
- número suficiente de estados;
- comparación final antes/después;
- presencia del prior;
- presencia del cierre.

El resumen validado es:

| Magnitud | Resultado |
|---|---:|
| Poses | `16` |
| Restricciones de odometría | `15` |
| Cierres de ciclo | `1` |
| Factores totales | `17` |
| Estados | `82` |
| Iteraciones | `5` |
| Convergencia detectada | `sí` |
| Coste inicial | `194.795099744932` |
| Coste final | `0.312613755810` |
| RMSE inicial | `0.298279615 m` |
| RMSE final | `0.109646409 m` |
| Cierre inicial | `0.639933439 m` |
| Cierre final | `0.000464203 m` |
| RMSE angular inicial | `3.802989299°` |
| RMSE angular final | `0.396951040°` |
| Rango sin prior | `45` |
| Nulidad sin prior | `3` |
| Rango con prior | `48` |
| Nulidad con prior | `0` |
| Forma de J | `(51, 48)` |
| Forma de H | `(48, 48)` |

Las reducciones relativas son:


```text
coste:
99.839517 %

RMSE de posición:
63.240395 %

error de cierre:
99.927461 %
```

La idea central del código es:

```text
la odometría produce
una trayectoria localmente coherente

el cierre revela
una inconsistencia global

el prior fija
el sistema de referencia

la optimización modifica
todas las poses

el coste y el error de cierre
disminuyen conjuntamente
```

---

### 6.2.46. Resultado visual

![Pose Graph SLAM 2D: antes y después de optimizar](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/02_pose_graph_slam_basico.png)

La figura final presenta una comparación directa entre la estimación inicial y el resultado optimizado.

#### Panel izquierdo: antes de optimizar

Muestra:

- la trayectoria real de referencia;
- la trayectoria inicial obtenida mediante odometría;
- las dieciséis poses;
- las restricciones consecutivas;
- el prior sobre `x0`;
- el cierre `x15 → x0`;
- la separación entre la última pose estimada y el origen.

La odometría conserva una forma local razonable, pero la trayectoria estimada no cierra.

Las métricas iniciales son:


```text
coste:
194.795100

RMSE:
0.298280 m

error de cierre:
0.639933 m
```

#### Panel derecho: después de optimizar

Muestra:

- la misma trayectoria real;
- la trayectoria corregida;
- las poses optimizadas;
- el prior;
- el cierre prácticamente satisfecho;
- la redistribución de las correcciones.

Las métricas finales son:


```text
coste:
0.312614

RMSE:
0.109646 m

error de cierre:
0.000464 m
```

El prior mantiene `x0` fijada al marco global.

Las demás poses cambian de forma gradual para conservar la coherencia de la odometría y satisfacer el cierre.

#### Panel inferior: convergencia

La gráfica inferior normaliza:

```text
coste

RMSE

error de cierre
```

dividiendo cada magnitud por su valor inicial.

Así, las tres curvas comienzan en:

$$
1
$$

y muestran su reducción a lo largo de las iteraciones.

El coste y el error de cierre caen de forma muy pronunciada en las dos primeras iteraciones.

El RMSE también disminuye, aunque la solución final no coincide exactamente con el ground truth porque el optimizador intenta satisfacer mediciones ruidosas, no copiar la trayectoria real.

El mensaje visual principal es:

```text
antes:
la cadena odométrica contiene deriva

después:
el prior y el cierre permiten
una solución globalmente coherente
```

---

### 6.2.47. Vídeo o demostración visual

[02_pose_graph_slam_basico.webm](https://github.com/user-attachments/assets/1b079c4a-62bd-49e7-aaa8-17f8f88d0817)

El vídeo graba la demostración completa desde la creación del grafo hasta la comparación final.

La secuencia comienza explicando:

```text
poses = vértices

mediciones = aristas
```

Después aparecen progresivamente:

```text
x0
x1
x2
...
x15
```

A continuación se añade el prior:

```text
prior_x0:
fija x0
```

El vídeo incorpora después las restricciones de odometría:

```text
odom_0_1
odom_1_2
...
odom_14_15
```

La trayectoria inicial se obtiene integrando estas mediciones.

Aunque las aristas consecutivas se satisfacen, aparece deriva global.

Después se incorpora el cierre de ciclo:

$$
x_{15}
\longleftrightarrow
x_0
$$

La medición del cierre entra en conflicto con la trayectoria inicial.

La animación muestra entonces:

```text
coste alto

RMSE inicial

error de cierre grande

pose final separada del origen
```

Comienza la optimización de Levenberg-Marquardt.

En cada iteración se calculan:

$$
e
$$

$$
J
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

y se resuelve:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

Las poses se actualizan mediante:

$$
x_i
\leftarrow
x_i\oplus\Delta x_i
$$

El vídeo muestra estados interpolados entre dos iteraciones para que el movimiento de la trayectoria sea continuo.

Durante la optimización aparecen:

```text
iteración

coste

RMSE

error de cierre

damping

norma del incremento

aceptación del paso
```

La evolución principal es:

| Iteración | Coste | RMSE | Error de cierre |
|---:|---:|---:|---:|
| `0` | `194.795099745` | `0.298279615 m` | `0.639933439 m` |
| `1` | `2.101338918` | `0.118170528 m` | `0.065967556 m` |
| `2` | `0.312714507` | `0.110697842 m` | `0.000448585 m` |
| `3` | `0.312613836` | `0.109683725 m` | `0.000463821 m` |
| `4` | `0.312613756` | `0.109646792 m` | `0.000464199 m` |
| `5` | `0.312613756` | `0.109646409 m` | `0.000464203 m` |

La primera iteración mueve todas las poses de forma apreciable.

La segunda reduce el cierre hasta una magnitud inferior al milímetro.

Las iteraciones restantes refinan la trayectoria y estabilizan el coste.

El vídeo termina mostrando simultáneamente:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada

prior

odometría

cierre de ciclo

curvas de convergencia
```

La comparación final es:


```text
coste:
194.795100
→
0.312614

RMSE:
0.298280 m
→
0.109646 m

cierre:
0.639933 m
→
0.000464 m
```

El mensaje final es:

```text
el cierre de ciclo no corrige
únicamente la última pose

la inconsistencia se distribuye
por todo el pose graph

la odometría aporta
continuidad local

el prior y el cierre aportan
coherencia global
```

---

### 6.2.48. Resumen rápido

- Pose Graph SLAM estima una trayectoria mediante un grafo.
- Los vértices representan poses.
- Las aristas representan mediciones.
- Una pose 2D tiene tres componentes.
- La odometría conecta poses consecutivas.
- Un cierre conecta poses alejadas.
- Un prior fija el sistema de referencia.
- Las mediciones son transformaciones relativas.
- La predicción es \(x_i^{-1}\oplus x_j\).
- El residuo compara medición y predicción.
- Las poses pertenecen a \(SE(2)\) o \(SE(3)\).
- No deben tratarse como simples puntos.
- El mapa logarítmico produce errores locales.
- Cada arista tiene una covarianza.
- La información es la inversa de la covarianza.
- El coste global suma errores ponderados.
- La odometría proporciona una inicialización.
- La inicialización puede contener deriva.
- Un ciclo crea redundancia.
- La redundancia permite detectar inconsistencias.
- Un cierre añade una restricción de largo alcance.
- Sin prior existe libertad de gauge.
- En 2D el gauge tiene tres grados de libertad.
- La optimización linealiza los residuos.
- Cada arista produce dos bloques de jacobiano.
- El prior produce un bloque.
- El jacobiano global es disperso.
- La Hessiana aproximada es \(J^T\Omega J\).
- El gradiente es \(J^T\Omega e\).
- Gauss-Newton resuelve un sistema lineal local.
- Levenberg-Marquardt añade damping.
- Las poses se actualizan mediante incrementos locales.
- El coste debe reducirse.
- La convergencia se comprueba iterativamente.
- La corrección no afecta solo a la pose final.
- El error se redistribuye por la trayectoria.
- La odometría conserva coherencia local.
- El cierre aporta coherencia global.
- Varios cierres pueden reforzar la solución.
- Un falso cierre puede corromper el grafo.
- Los kernels robustos reducen el efecto de outliers.
- El front-end detecta y valida restricciones.
- El back-end optimiza las poses.
- Los keyframes reducen el tamaño del problema.
- Pose Graph SLAM puede ser 2D o 3D.
- La estructura dispersa permite escalar.
- La trayectoria inicial debe conservarse para comparar.
- El prior, la odometría y el cierre cumplen funciones distintas.
- Pose Graph SLAM es una forma central de Graph SLAM.
- La comparación antes/después muestra el efecto global de la optimización.

---

### 6.2.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Introduce la deriva que motiva la optimización |
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Explica variables y factores |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define el residuo de una arista |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Construye el objetivo global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Pondera odometría y cierres |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | Elimina la libertad de gauge |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Explica Gauss-Newton y Levenberg-Marquardt |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Explica el sistema disperso |
| Graph SLAM | Generaliza el uso de grafos de restricciones |
| Odometría | Produce la cadena inicial de poses |
| Optimización | Ajusta conjuntamente todas las variables |
| Priors | Definen el marco de referencia |
| Loop closure | Introduce restricciones de largo alcance |
| Front-end | Genera odometría y cierres |
| Back-end | Resuelve el pose graph |
| Keyframes | Seleccionan las poses que se convierten en nodos |
| GTSAM | Implementa factores y optimización de grafos |
| g2o | Implementa optimización de grafos dispersos |
| Ceres Solver | Resuelve mínimos cuadrados no lineales por bloques |

---

### 6.2.50. Siguiente lectura recomendada

Después de comprender Pose Graph SLAM, la continuidad natural es:

```text
odometría
→ trayectoria inicial

cierre de ciclo
→ restricción redundante

residuos y jacobianos
→ sistema lineal disperso

optimización
→ trayectoria corregida
```

Las siguientes lecturas recomendadas son:

1. **Detección de cierres de ciclo**  
   Para comprender cómo se genera una arista entre poses alejadas.

2. **Kernels robustos y rechazo de outliers**  
   Para evitar que un cierre falso corrompa el grafo.

3. **Pose Graph SLAM en \(SE(3)\)**  
   Para extender el problema a robots y cámaras 3D.

4. **Optimización incremental**  
   Para actualizar el grafo mientras llegan nuevas poses.

5. **SLAM visual**  
   Para generar odometría y cierres a partir de imágenes.

6. **Landmark SLAM**  
   Para añadir puntos del mapa como variables explícitas.

7. **Graph SLAM completo**  
   Para combinar poses, landmarks, sensores y factores heterogéneos.

> **Idea de continuidad:**  
> Pose Graph SLAM convierte la trayectoria del robot en una red de restricciones relativas. La odometría aporta continuidad local, el prior fija el marco global y los cierres de ciclo añaden información redundante. La optimización utiliza todas esas relaciones para redistribuir la deriva y obtener una trayectoria coherente.

---

<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

Un cierre de bucle aparece cuando el robot reconoce que ha regresado a un lugar visitado anteriormente.

En ese momento se añade una nueva restricción entre dos poses alejadas en el tiempo:

$$
x_i
\longleftrightarrow
x_j
$$

con:

$$
|i-j|\gg1
$$

Aunque ambas poses estén separadas por muchos pasos de odometría, pueden corresponder a posiciones cercanas en el espacio.

```text
separación temporal grande

proximidad espacial pequeña
```

La nueva arista permite detectar que la trayectoria odométrica acumuló deriva.

Antes del cierre:

```text
x0 ─ x1 ─ x2 ─ ... ─ xN
```

Después del cierre:

```text
x0 ─ x1 ─ x2 ─ ... ─ xN
╰─────────────────────╯
       loop closure
```

La optimización utiliza esa nueva información para redistribuir el error por toda la trayectoria.

$$
X^*
=
\arg\min_X
\left[
\sum_{(i,j)\in E_{\mathrm{odom}}}
e_{ij}^T\Omega_{ij}e_{ij}
+
\sum_{(i,j)\in E_{\mathrm{loop}}}
e_{ij}^T\Omega_{ij}e_{ij}
+
e_0^T\Omega_0e_0
\right]
$$

```mermaid
flowchart LR
    A["Observación actual"]
    B["Base de lugares anteriores"]
    C["Candidato de cierre"]
    D["Verificación geométrica"]
    E["Transformación relativa"]
    F["Arista de loop closure"]
    G["Optimización del pose graph"]
    H["Trayectoria corregida"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H

    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam"
```

El cierre de bucle tiene dos partes claramente diferenciadas:

```text
detección:
¿hemos estado aquí antes?

estimación geométrica:
¿qué transformación relaciona ambas poses?
```

Reconocer visualmente un lugar no es suficiente.

También es necesario comprobar que las observaciones son geométricamente compatibles antes de añadir la nueva arista al grafo.

---

### 6.3.1. Idea central

La odometría proporciona información local entre instantes consecutivos.

El cierre de bucle añade información global entre instantes alejados.

```text
odometría:
continuidad local

loop closure:
coherencia global
```

La nueva restricción no elimina el ruido de las mediciones.

Permite que el optimizador encuentre una trayectoria más coherente con todas ellas.

---

### 6.3.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir un cierre de bucle;
2. distinguir cierre de bucle y cierre de trayectoria;
3. explicar por qué la odometría acumula deriva;
4. identificar poses alejadas temporalmente;
5. identificar poses próximas espacialmente;
6. explicar el reconocimiento de lugares;
7. distinguir detección y verificación;
8. comprender la generación de candidatos;
9. interpretar una base de datos de lugares;
10. reconocer descriptores globales;
11. reconocer descriptores locales;
12. comprender un vocabulario visual;
13. explicar el papel de las características ORB;
14. interpretar correspondencias entre imágenes;
15. explicar la asociación de datos;
16. reconocer el aliasing perceptual;
17. definir un falso positivo;
18. definir un falso negativo;
19. explicar la consistencia temporal;
20. explicar la verificación geométrica;
21. estimar conceptualmente una transformación relativa;
22. interpretar un cierre en \(SE(2)\);
23. interpretar un cierre en \(SE(3)\);
24. construir un factor de loop closure;
25. definir su residuo;
26. interpretar su covarianza;
27. interpretar su matriz de información;
28. explicar cómo cambia la topología del grafo;
29. comprender la redundancia creada por el ciclo;
30. explicar la inconsistencia del ciclo;
31. comprender la redistribución del error;
32. explicar por qué no se corrige una sola pose;
33. interpretar múltiples cierres;
34. detectar cierres incompatibles;
35. comprender las funciones robustas;
36. reconocer kernels robustos;
37. comprender switchable constraints;
38. comprender dynamic covariance scaling;
39. distinguir front-end y back-end;
40. comprender cierres online;
41. relacionar cierres con keyframes;
42. conectar el concepto con ORB-SLAM3;
43. interpretar métricas de detección;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura antes/después;
47. planificar una animación completa;
48. conectar loop closure con Pose Graph SLAM;
49. conectar loop closure con asociación de datos;
50. conectar loop closure con robustez.

---

### 6.3.3. Qué es un cierre de bucle

Un cierre de bucle es una medición que relaciona la pose actual con una pose anterior correspondiente a un lugar ya visitado.

La arista puede escribirse como:

$$
z_{ij}^{\mathrm{loop}}
$$

y su predicción es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo compara ambas transformaciones.

---

### 6.3.4. Cierre de bucle y cierre de trayectoria

No son exactamente lo mismo.

#### Cierre de trayectoria

El robot termina físicamente cerca del punto inicial.

#### Cierre de bucle

El sistema detecta esa revisita y añade una restricción.

Puede existir cierre físico sin que el sistema lo reconozca.

También puede existir una detección falsa entre lugares distintos.

---

### 6.3.5. Por qué es necesario

La trayectoria construida solo con odometría puede terminar desplazada:

$$
\hat x_N
\neq
x_N^{\mathrm{real}}
$$

Si el robot vuelve al inicio:

$$
x_N^{\mathrm{real}}
\approx
x_0^{\mathrm{real}}
$$

pero la odometría produce:

$$
\hat x_N
\neq
\hat x_0
$$

la diferencia representa deriva acumulada.

---

### 6.3.6. Distancia temporal y distancia espacial

Dos poses consecutivas tienen poca separación temporal:

$$
|i-j|\approx1
$$

Un cierre de bucle conecta poses con:

$$
|i-j|\gg1
$$

pero cuya distancia espacial puede ser pequeña:

$$
\left\|
p_i-p_j
\right\|_2
\approx0
$$

Esta combinación permite crear una restricción de largo alcance.

---

### 6.3.7. Reconocimiento de lugares

El reconocimiento de lugares intenta responder:

```text
¿la observación actual corresponde
a un lugar que ya aparece
en la base de datos?
```

La entrada puede ser:

- una imagen;
- un conjunto de imágenes;
- un escaneo LiDAR;
- una nube de puntos;
- landmarks;
- una descripción semántica;
- una combinación de sensores.

---

### 6.3.8. Revisita

Una revisita ocurre cuando el robot observa de nuevo una región del entorno.

La apariencia puede haber cambiado por:

- iluminación;
- punto de vista;
- estación;
- clima;
- objetos móviles;
- personas;
- oclusiones;
- cambios estructurales.

El sistema debe reconocer el lugar pese a estas variaciones.

---

### 6.3.9. Base de datos de lugares

Los keyframes anteriores pueden almacenarse en una base de datos.

Cada entrada puede contener:

```text
identificador de keyframe

descriptor global

descriptores locales

landmarks observados

pose estimada

conexiones de covisibilidad

marca temporal
```

La observación actual se compara con esta base para recuperar candidatos.

---

### 6.3.10. Generación de candidatos

La detección completa no debería comparar exhaustivamente todas las observaciones con todas las anteriores cuando el mapa es grande.

Primero se genera un conjunto pequeño de candidatos:

$$
\mathcal{C}_t
=
\left\{
k_1,k_2,\ldots,k_m
\right\}
$$

Después se verifica cada candidato con pruebas más costosas.

---

### 6.3.11. Descriptor global

Un descriptor global resume una observación completa mediante un vector:

$$
d_t\in\mathbb{R}^D
$$

Dos observaciones se comparan mediante una distancia o similitud:

$$
s(d_t,d_k)
$$

Una similitud alta indica un posible cierre, pero no demuestra por sí sola que la geometría sea correcta.

---

### 6.3.12. Descriptores locales

Los descriptores locales representan regiones concretas de una imagen o nube de puntos.

Cada característica puede incluir:

```text
posición en la observación

orientación

escala

descriptor

respuesta

identificador de landmark
```

Las correspondencias locales permiten verificar la transformación entre dos lugares.

---

### 6.3.13. Características ORB

ORB combina:

```text
detección de puntos FAST

orientación

descriptor binario BRIEF orientado
```

Los descriptores binarios pueden compararse mediante distancia de Hamming.

En un sistema visual, las coincidencias ORB pueden utilizarse para:

- reconocimiento de lugares;
- asociación de landmarks;
- estimación de pose;
- verificación geométrica;
- relocalización.

---

### 6.3.14. Vocabulario visual

Un vocabulario visual agrupa descriptores locales en palabras visuales.

Cada imagen puede representarse mediante un histograma:

$$
h_t=
\begin{bmatrix}
w_1&w_2&\cdots&w_M
\end{bmatrix}
$$

Las imágenes con palabras similares se recuperan como candidatos.

La etapa se conoce habitualmente como:

```text
Bag of Visual Words
```

---

### 6.3.15. Puntuación de similitud

Para cada candidato se calcula una puntuación:

$$
s_{t,k}
$$

Se puede exigir:

$$
s_{t,k}>\tau_s
$$

donde:

$$
\tau_s
$$

es un umbral.

Un umbral bajo aumenta la sensibilidad, pero también puede aumentar los falsos positivos.

---

### 6.3.16. Asociación de datos

La asociación de datos determina qué elementos de la observación actual corresponden a elementos anteriores.

Por ejemplo:

$$
f_a^{(t)}
\longleftrightarrow
f_b^{(k)}
$$

La asociación puede realizarse entre:

- puntos visuales;
- líneas;
- planos;
- landmarks;
- segmentos LiDAR;
- objetos;
- lugares completos.

---

### 6.3.17. Alising perceptual

El aliasing perceptual aparece cuando lugares diferentes tienen apariencias similares.

Ejemplos:

- pasillos repetidos;
- puertas idénticas;
- fachadas similares;
- estanterías;
- aparcamientos;
- zonas industriales;
- habitaciones simétricas.

El sistema puede confundir dos lugares y proponer un cierre falso.

---

### 6.3.18. Falso positivo

Un falso positivo ocurre cuando el sistema acepta un cierre entre lugares distintos.

```text
lugar A
se interpreta como
lugar B
```

Este error es especialmente peligroso porque introduce una restricción global incorrecta.

Una sola arista falsa puede deformar gran parte del mapa.

---

### 6.3.19. Falso negativo

Un falso negativo ocurre cuando el robot revisita un lugar, pero el sistema no detecta el cierre.

La trayectoria conserva deriva, aunque el grafo no queda necesariamente corrompido.

En muchos sistemas es preferible perder algún cierre antes que aceptar uno incorrecto.

---

### 6.3.20. Consistencia temporal

Una detección aislada puede ser débil.

Puede exigirse que varios keyframes consecutivos recuperen candidatos coherentes:

```text
frame t:
candidato k

frame t+1:
candidato k+1

frame t+2:
candidato k+2
```

La coherencia temporal reduce coincidencias accidentales.

---

### 6.3.21. Consistencia de covisibilidad

En SLAM visual, los keyframes y landmarks forman una red de covisibilidad.

Un buen candidato de cierre suele estar respaldado por keyframes vecinos que observan landmarks relacionados.

La detección puede reforzarse utilizando:

- vecinos de covisibilidad;
- grupos de keyframes;
- landmarks compartidos;
- consistencia local del mapa.

---

### 6.3.22. Verificación geométrica

Después de recuperar un candidato se comprueba si las correspondencias admiten una transformación geométrica consistente.

El proceso puede incluir:

```text
establecer correspondencias

estimar una transformación

contar inliers

rechazar outliers

refinar la transformación

comprobar el error
```

Solo después se añade la arista al grafo.

---

### 6.3.23. RANSAC

RANSAC estima un modelo a partir de subconjuntos pequeños y cuenta cuántas correspondencias son compatibles.

El resultado separa:

```text
inliers:
correspondencias coherentes

outliers:
correspondencias incompatibles
```

Se puede exigir:

$$
N_{\mathrm{inliers}}
\ge
N_{\min}
$$

y:

$$
\frac{N_{\mathrm{inliers}}}{N_{\mathrm{matches}}}
\ge
\rho_{\min}
$$

---

### 6.3.24. Estimación de pose relativa en 2D

En un pose graph 2D, el cierre proporciona:

$$
z_{ij}^{\mathrm{loop}}
=
\begin{bmatrix}
\Delta x_{ij}\\
\Delta y_{ij}\\
\Delta\theta_{ij}
\end{bmatrix}
$$

La transformación puede obtenerse mediante:

- alineamiento de escaneos;
- landmarks 2D;
- balizas;
- correspondencias geométricas;
- información externa.

---

### 6.3.25. Estimación de pose relativa en 3D

En 3D, la medición pertenece a:

$$
SE(3)
$$

y contiene:

- tres componentes de traslación;
- tres grados de libertad de rotación.

La transformación puede estimarse mediante:

- PnP;
- matriz esencial;
- alineamiento de nubes;
- ICP;
- correspondencias 3D-3D;
- fusión visual-inercial.

---

### 6.3.26. PnP

Cuando existen puntos 3D conocidos y observaciones 2D actuales, PnP estima la pose de la cámara.

Las correspondencias son:

$$
P_j^{3D}
\longleftrightarrow
p_j^{2D}
$$

La pose se acepta si existe un número suficiente de inliers y un error de reproyección pequeño.

---

### 6.3.27. Matriz esencial

Con dos cámaras calibradas y correspondencias 2D-2D puede estimarse una matriz esencial:

$$
E
$$

que satisface:

$$
p_j'^TEp_j\approx0
$$

A partir de ella se recuperan una rotación y una dirección de traslación.

En sistemas monoculares, la escala puede requerir información adicional.

---

### 6.3.28. Alineamiento de escaneos

En SLAM LiDAR, dos observaciones pueden alinearse buscando una transformación:

$$
T_{ij}
$$

que minimice la distancia entre puntos o superficies correspondientes.

Un cierre puede verificarse mediante:

- ICP;
- Generalized ICP;
- NDT;
- correspondencias de características;
- registro sobre submapas.

---

### 6.3.29. Medición de loop closure

Una vez verificada la geometría se obtiene:

$$
z_{ij}^{\mathrm{loop}}
$$

La medición debe almacenarse con:

```text
pose origen

pose destino

transformación relativa

covarianza

matriz de información

calidad

número de inliers

método de verificación
```

---

### 6.3.30. Factor de cierre de bucle

El factor conecta dos variables:

$$
x_i
$$

y:

$$
x_j
$$

Su predicción es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo geométrico puede escribirse como:

$$
e_{ij}^{\mathrm{loop}}
=
\operatorname{Log}
\left[
\left(
z_{ij}^{\mathrm{loop}}
\right)^{-1}
\oplus
x_i^{-1}
\oplus
x_j
\right]
$$

---

### 6.3.31. Incertidumbre del cierre

La medición no debe considerarse exacta.

Se asocia una covarianza:

$$
\Sigma_{ij}^{\mathrm{loop}}
$$

La incertidumbre puede depender de:

- número de correspondencias;
- distribución espacial;
- error de reproyección;
- geometría observada;
- solapamiento de escaneos;
- degeneración;
- calidad de calibración.

---

### 6.3.32. Matriz de información del cierre

La información es:

$$
\Omega_{ij}^{\mathrm{loop}}
=
\left(
\Sigma_{ij}^{\mathrm{loop}}
\right)^{-1}
$$

Una información demasiado alta obliga al optimizador a satisfacer el cierre casi exactamente.

Si la medición es incorrecta, esto puede deformar gravemente el grafo.

---

### 6.3.33. Coste del cierre

La contribución cuadrática es:

$$
F_{ij}^{\mathrm{loop}}
=
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

El coste total combina:

$$
F(X)
=
F_{\mathrm{prior}}
+
F_{\mathrm{odom}}
+
F_{\mathrm{loop}}
$$

La solución equilibra todas las restricciones según sus incertidumbres.

---

### 6.3.34. Cambio topológico del grafo

Antes del cierre, una trayectoria odométrica suele formar un árbol.

En una cadena:

$$
|E|=|V|-1
$$

Al añadir una arista de cierre:

$$
|E|=|V|
$$

aparece al menos un ciclo.

La nueva redundancia permite comparar caminos alternativos entre poses.

---

### 6.3.35. Inconsistencia del ciclo

En un ciclo ideal, la composición de mediciones debería aproximar la identidad:

$$
z_{01}
\oplus
z_{12}
\oplus
\cdots
\oplus
z_{N0}
\approx
I
$$

La deriva produce:

$$
z_{01}
\oplus
z_{12}
\oplus
\cdots
\oplus
z_{N0}
\neq
I
$$

La optimización intenta repartir esa inconsistencia.

---

### 6.3.36. Redistribución del error

El cierre no indica qué pose individual es la responsable.

La deriva procede de muchas mediciones.

Por ello, la corrección debe distribuirse.

```text
antes:
error concentrado visualmente
entre final e inicio

después:
pequeñas modificaciones
a lo largo de la trayectoria
```

---

### 6.3.37. Por qué no se mueve solo la última pose

Supongamos:

```text
xN-2 ─ xN-1 ─ xN
```

Si únicamente se desplaza $x_N$, la última odometría deja de cumplirse:

$$
e_{N-1,N}^{\mathrm{odom}}
$$

aumenta.

Al mover varias poses gradualmente, los residuos odométricos permanecen pequeños y el cierre se satisface mejor.

---

### 6.3.38. Múltiples cierres

Un recorrido largo puede producir:

$$
E_{\mathrm{loop}}
=
\left\{
(i_1,j_1),
(i_2,j_2),
\ldots
\right\}
$$

Los cierres compatibles refuerzan la geometría global.

También pueden:

- conectar submapas;
- reducir incertidumbre;
- estabilizar orientación;
- recuperar escala;
- mejorar relocalización.

---

### 6.3.39. Consistencia entre cierres

Dos cierres pueden ser individualmente plausibles, pero mutuamente incompatibles.

Se pueden comprobar ciclos formados por varias aristas:

$$
z_{ab}
\oplus
z_{bc}
\oplus
z_{ca}
\approx
I
$$

Una inconsistencia grande sugiere:

- asociación incorrecta;
- transformación mal estimada;
- covarianza inadecuada;
- calibración incorrecta.

---

### 6.3.40. Funciones de coste robustas

El coste cuadrático crece como:

$$
s
=
e^T\Omega e
$$

Un outlier grande puede dominar la optimización.

Una función robusta sustituye:

$$
s
$$

por:

$$
\rho(s)
$$

de modo que los residuos extremos tengan menos influencia.

---

### 6.3.41. Kernels robustos

Algunos kernels habituales son:

- Huber;
- Cauchy;
- Tukey;
- Geman-McClure;
- DCS.

Con Huber:

$$
\rho(s)
=
\begin{cases}
s,& \sqrt{s}\le\delta\\
2\delta\sqrt{s}-\delta^2,& \sqrt{s}>\delta
\end{cases}
$$

Los residuos pequeños siguen siendo casi cuadráticos.

Los residuos grandes se penalizan con menor crecimiento.

---

### 6.3.42. Switchable constraints

Una restricción conmutable introduce una variable:

$$
s_{ij}\in[0,1]
$$

que controla la influencia del cierre.

El residuo puede escribirse como:

$$
s_{ij}e_{ij}
$$

Si el cierre es coherente:

$$
s_{ij}\approx1
$$

Si resulta incompatible:

$$
s_{ij}\approx0
$$

---

### 6.3.43. Dynamic Covariance Scaling

Dynamic Covariance Scaling reduce dinámicamente el peso de una restricción cuando su residuo es demasiado grande.

Conceptualmente:

$$
\Omega_{ij}^{\mathrm{efectiva}}
=
w_{ij}\Omega_{ij}
$$

con:

$$
0\le w_{ij}\le1
$$

Un cierre coherente mantiene un peso alto.

Un posible outlier recibe un peso menor.

---

### 6.3.44. Errores comunes

#### Añadir una arista solo por similitud visual

La similitud genera candidatos, no una prueba geométrica.

#### No comprobar inliers

Un conjunto pequeño de coincidencias puede ser accidental.

#### Utilizar una covarianza arbitrariamente pequeña

El cierre dominará toda la optimización.

#### No diferenciar detección y estimación

Reconocer el lugar y calcular la transformación son tareas distintas.

#### Aceptar lugares repetitivos

El aliasing perceptual puede producir falsos positivos.

#### No usar separación temporal mínima

Keyframes consecutivos pueden parecerse sin constituir un cierre útil.

#### No comprobar consistencia temporal

Una detección aislada puede ser inestable.

#### No comprobar consistencia de covisibilidad

Los vecinos del candidato también deberían ser razonables.

#### Añadir la arista con el sentido invertido

Debe respetarse la convención origen-destino.

#### Mezclar sistemas de referencia

La medición relativa debe expresarse en el marco esperado.

#### No normalizar ángulos

Pueden aparecer residuos cercanos a \(2\pi\).

#### Optimizar sin prior

El sistema conserva libertad de gauge.

#### Corregir solo la última pose

Se rompen las restricciones de odometría.

#### No utilizar robustez

Un único cierre falso puede corromper el mapa.

#### Evaluar únicamente el coste total

También deben revisarse residuos por tipo de factor.

#### No conservar la trayectoria anterior

La comparación antes/después es necesaria.

#### Confundir cierre real con cierre detectado

El robot puede regresar sin que el sistema lo reconozca.

#### Confiar únicamente en el ground truth

El ground truth sirve para evaluar, no para crear el cierre en una ejecución real.

#### No revisar degeneraciones geométricas

Algunas configuraciones no permiten estimar bien todos los grados de libertad.

#### Aceptar una mejora de cierre que empeore todo el mapa

Deben comprobarse coste, RMSE, odometría y consistencia global.

---

### 6.3.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `03_loop_closure.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/03_loop_closure.py)

El programa simula el proceso completo de cierre de bucle:

```text
trayectoria real cerrada

odometría con deriva

base de lugares anteriores

generación de candidatos

candidato falso por aliasing perceptual

candidato verdadero

verificación geométrica mediante RANSAC

creación de la arista de loop closure

optimización robusta del pose graph
```

El ejemplo contiene:

```text
25 poses

24 restricciones de odometría

1 prior sobre x0

5 candidatos recuperados

1 candidato verdadero aceptado

1 candidato falso destacado

1 arista de loop closure

100 estados didácticos
```

La estructura antes de aceptar el cierre es:

```text
prior ─ x0 ─ x1 ─ x2 ─ ... ─ x23 ─ x24
```

Después de verificar el lugar inicial se añade:

```text
prior ─ x0 ─ x1 ─ x2 ─ ... ─ x23 ─ x24
          ╲____________________________╱
                     loop
```

Los parámetros deterministas son:

```python
# ---------------------------------------------------------------------------

NUMERO_POSES = 25
INDICE_CANDIDATO_FALSO = 8
SEPARACION_TEMPORAL_MINIMA = 8
UMBRAL_SIMILITUD = 0.93
UMBRAL_INLIER = 0.065
MINIMO_INLIERS = 24
MINIMA_FRACCION_INLIERS = 0.55
MAXIMO_RMSE_GEOMETRICO = 0.050
EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 35
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER_LOOP = 15.0

SIGMAS_PRIOR = np.array([0.015, 0.015, np.deg2rad(0.35)], dtype=float)
SIGMAS_ODOMETRIA = np.array([0.085, 0.075, np.deg2rad(2.0)], dtype=float)
SIGMAS_CIERRE = np.array([0.040, 0.040, np.deg2rad(0.9)], dtype=float)

SESGO_ESCALA = 1.010
SESGO_LATERAL = 0.008
SESGO_ANGULAR_GRADOS = 0.31


```

No se utilizan números aleatorios. Todas las correspondencias, outliers, candidatos, iteraciones y métricas son reproducibles.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")
    return (angulo + np.pi) % (2.0 * np.pi) - np.pi
```

La función transforma cualquier ángulo al intervalo:

$$
[-\pi,\pi)
$$

Esto evita discontinuidades al comparar orientaciones equivalentes.

---

#### Validación de una pose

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

Cada pose 2D se representa mediante:

$$
x_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}\\
\theta_i
\end{bmatrix}
$$

La función exige tres componentes finitas y normaliza la orientación.

---

#### Validación de una trayectoria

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

Una trayectoria debe tener forma:

$$
X\in\mathbb{R}^{N\times3}
$$

Cada fila contiene una pose completa.

---

#### Conversión de pose a matriz de $SE(2)$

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

La pose se representa mediante:

$$
T(x)=
\begin{bmatrix}
\cos\theta&-\sin\theta&p_x\\
\sin\theta&\cos\theta&p_y\\
0&0&1
\end{bmatrix}
$$

---

#### Conversión de matriz a pose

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

La orientación se recupera mediante:

$$
\theta=
\operatorname{atan2}(T_{21},T_{11})
$$

También se valida la estructura homogénea de la matriz.

---

#### Composición de poses

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

La composición geométrica es:

$$
T(x_a\oplus x_b)
=
T(x_a)T(x_b)
$$

---

#### Inversión de una pose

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

Para:

$$
T=
\begin{bmatrix}
R&t\\
0&1
\end{bmatrix}
$$

se utiliza:

$$
T^{-1}
=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Movimiento relativo

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

La relación entre dos poses es:

$$
z_{ij}
=
x_i^{-1}\oplus x_j
$$

Esta es la magnitud almacenada por las aristas de odometría y cierre.

---

#### Aplicación de incrementos locales

```python
def aplicar_incremento_local(pose, incremento):
    """Aplica una perturbación local por la derecha."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento"),
    )
```

La actualización utilizada por la optimización es:

$$
x_i^{\mathrm{nuevo}}
=
x_i\oplus\Delta x_i
$$

---

#### Transformación de puntos

```python
def transformar_puntos_se2(pose, puntos):
    """Aplica una transformación de SE(2) a puntos 2D."""

    pose = validar_pose(pose)
    puntos = np.asarray(puntos, dtype=float)
    if puntos.ndim != 2 or puntos.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    if not np.all(np.isfinite(puntos)):
        raise ValueError("Los puntos deben ser finitos.")

    c = np.cos(pose[2])
    s = np.sin(pose[2])
    rotacion = np.array([[c, -s], [s, c]], dtype=float)
    return puntos @ rotacion.T + pose[:2]
```

Una correspondencia geométrica utiliza conjuntos de puntos 2D.

Para una pose:

$$
T=(R,t)
$$

cada punto se transforma mediante:

$$
p'=Rp+t
$$

Esta función se utiliza para evaluar las hipótesis de RANSAC.

---

#### Covarianza diagonal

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

A partir de:

$$
\sigma=
\begin{bmatrix}
\sigma_x\\
\sigma_y\\
\sigma_\theta
\end{bmatrix}
$$

se construye:

$$
\Sigma=
\operatorname{diag}
\left(
\sigma_x^2,
\sigma_y^2,
\sigma_\theta^2
\right)
$$

---

#### Matriz de información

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

La información es:

$$
\Omega=\Sigma^{-1}
$$

La función comprueba que la covarianza sea simétrica y definida positiva.

---

#### Creación de la trayectoria real

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria cerrada con forma de cuadrado redondeado."""

    numero_poses = int(numero_poses)
    if numero_poses < 17:
        raise ValueError("Se requieren al menos diecisiete poses.")

    parametro = np.linspace(0.0, 2.0 * np.pi, numero_poses, dtype=float)
    coseno = np.cos(parametro)
    seno = np.sin(parametro)

    # Superelipse con exponente 4: cuadrado suave sin esquinas discontinuas.
    x = 4.6 * np.sign(coseno) * np.sqrt(np.abs(coseno))
    y = 3.5 * np.sign(seno) * np.sqrt(np.abs(seno))

    x -= x[0]
    y -= y[0]

    dx = np.gradient(x)
    dy = np.gradient(y)
    theta = np.arctan2(dy, dx)

    trayectoria = np.column_stack((x, y, theta))
    trayectoria[-1] = trayectoria[0]
    return validar_trayectoria(trayectoria, "trayectoria real")
```

La trayectoria utiliza una superelipse con exponente cuatro.

Las posiciones se calculan como:

$$
x(s)
=
4.6\operatorname{sign}(\cos s)
\sqrt{|\cos s|}
$$

$$
y(s)
=
3.5\operatorname{sign}(\sin s)
\sqrt{|\sin s|}
$$

con:

$$
s\in[0,2\pi]
$$

La forma se aproxima a un cuadrado de esquinas redondeadas.

La orientación se obtiene a partir del gradiente de las posiciones.

La última pose se iguala exactamente a la primera:

$$
x_{24}^{\mathrm{real}}
=
x_0^{\mathrm{real}}
$$

Por tanto, el robot regresa físicamente al inicio.

---

#### Creación de la odometría con deriva

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva de escala, lateral y angular."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.0035 * np.sin(0.43 * indice)
        error_longitudinal = 0.0045 * np.cos(0.29 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.61 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + 0.10 * np.sin(0.35 * indice)
            + 0.04 * np.cos(0.21 * indice)
        )

        medida = validar_pose(
            np.array(
                [
                    ideal[0] * escala + error_longitudinal,
                    ideal[1] + error_lateral,
                    ideal[2] + error_angular,
                ],
                dtype=float,
            ),
            f"odometría {indice - 1}-{indice}",
        )

        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": np.asarray(ideales, dtype=float),
        "measured": np.asarray(medidas, dtype=float),
    }
```

La medición ideal es:

$$
z_{i-1,i}^{\mathrm{ideal}}
=
\left(
x_{i-1}^{\mathrm{real}}
\right)^{-1}
\oplus
x_i^{\mathrm{real}}
$$

La medida incorpora errores deterministas de escala, traslación lateral y orientación.

El factor de escala es:

$$
s_i
=
1.010
+
0.0035\sin(0.43i)
$$

El error longitudinal es:

$$
e_{x,i}
=
0.0045\cos(0.29i)
$$

El error lateral es:

$$
e_{y,i}
=
0.008
+
0.004\sin(0.61i)
$$

El error angular es:

$$
e_{\theta,i}
=
\operatorname{rad}
\left(
0.31
+
0.10\sin(0.35i)
+
0.04\cos(0.21i)
\right)
$$

---

#### Integración de la odometría

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de mediciones relativas."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")

    poses = [pose_inicial.copy()]
    for medicion in mediciones:
        poses.append(componer_poses_se2(poses[-1], medicion))
    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

La estimación inicial se obtiene mediante:

$$
x_i^{(0)}
=
x_{i-1}^{(0)}
\oplus
\tilde z_{i-1,i}
$$

La trayectoria conserva continuidad local, pero termina separada del origen.

---

#### Normalización de descriptores

```python
def _normalizar_vector(vector):
    """Normaliza un vector y evita divisiones por cero."""

    vector = np.asarray(vector, dtype=float)
    norma = float(np.linalg.norm(vector))
    if norma <= 1e-12:
        raise ValueError("No se puede normalizar un vector nulo.")
    return vector / norma
```

Los descriptores se normalizan con norma euclídea:

$$
\hat d
=
\frac{d}{\|d\|_2}
$$

Así, la similitud puede calcularse mediante producto escalar.

---

#### Descriptor de lugar

```python
def crear_descriptor_lugar(pose):
    """Crea un descriptor global determinista a partir de una pose real."""

    x, y, theta = validar_pose(pose)
    descriptor = np.array(
        [
            np.cos(0.31 * x),
            np.sin(0.27 * y),
            np.cos(theta),
            np.sin(theta),
            np.cos(0.17 * x + 0.23 * y),
            np.sin(0.21 * x - 0.19 * y),
            np.cos(0.13 * x * y),
            1.0,
        ],
        dtype=float,
    )
    return _normalizar_vector(descriptor)
```

Cada pose real produce un descriptor global determinista de ocho componentes.

El descriptor combina funciones trigonométricas de:

```text
posición x

posición y

orientación

combinaciones de posición
```

No pretende reproducir un descriptor visual real, sino representar de forma controlada una base de reconocimiento de lugares.

---

#### Base de lugares

```python
def crear_base_lugares(trayectoria_real):
    """Crea una base de keyframes con un alias visual controlado."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    descriptores = np.asarray(
        [crear_descriptor_lugar(pose) for pose in trayectoria_real],
        dtype=float,
    )

    # x8 se hace visualmente similar a x0 para simular aliasing perceptual.
    descriptores[INDICE_CANDIDATO_FALSO] = _normalizar_vector(
        0.90 * descriptores[0]
        + 0.10 * descriptores[INDICE_CANDIDATO_FALSO]
    )

    return [
        {
            "index": indice,
            "name": f"x{indice}",
            "descriptor": descriptor.copy(),
            "pose": trayectoria_real[indice].copy(),
        }
        for indice, descriptor in enumerate(descriptores)
    ]
```

La base contiene una entrada por keyframe:

```text
name

index

pose

descriptor
```

El descriptor de `x8` se modifica para hacerlo visualmente parecido a `x0`.

Esto crea un caso de aliasing perceptual:

```text
x8:
similitud visual alta

geometría:
incompatible
```

---

#### Similitud entre lugares

```python
def calcular_similitud_lugares(descriptor_a, descriptor_b):
    """Calcula similitud coseno entre dos descriptores."""

    descriptor_a = _normalizar_vector(descriptor_a)
    descriptor_b = _normalizar_vector(descriptor_b)
    return float(np.clip(descriptor_a @ descriptor_b, -1.0, 1.0))
```

La similitud utiliza el producto escalar entre descriptores normalizados:

$$
s(d_a,d_b)
=
\hat d_a^T\hat d_b
$$

Los valores cercanos a uno indican apariencia similar.

---

#### Generación de candidatos

```python
def generar_candidatos_loop(
    base_lugares,
    indice_actual,
    separacion_minima=SEPARACION_TEMPORAL_MINIMA,
    maximo_candidatos=5,
):
    """Recupera candidatos visuales respetando una separación temporal."""

    indice_actual = int(indice_actual)
    if not 0 <= indice_actual < len(base_lugares):
        raise ValueError("El índice actual no pertenece a la base.")

    descriptor_actual = base_lugares[indice_actual]["descriptor"]
    candidatos = []

    for entrada in base_lugares:
        indice = entrada["index"]
        separacion = abs(indice_actual - indice)
        if indice == indice_actual or separacion < separacion_minima:
            continue

        similitud = calcular_similitud_lugares(
            descriptor_actual,
            entrada["descriptor"],
        )
        candidatos.append(
            {
                "index": indice,
                "name": entrada["name"],
                "similarity": similitud,
                "temporal_separation": separacion,
                "passes_similarity": similitud >= UMBRAL_SIMILITUD,
            }
        )

    candidatos.sort(key=lambda item: (-item["similarity"], item["index"]))
    return candidatos[: int(maximo_candidatos)]
```

La observación actual se compara con las entradas anteriores.

Un lugar puede convertirse en candidato si cumple:

$$
s(d_t,d_k)
\ge
0.93
$$

y:

$$
|t-k|
\ge
8
$$

La separación temporal mínima evita considerar poses cercanas como cierres globales.

---

#### Patrón de puntos para correspondencias

```python
def crear_puntos_base_correspondencias(numero=44):
    """Crea un patrón 2D no degenerado para la verificación geométrica."""

    numero = int(numero)
    if numero < 8:
        raise ValueError("Se requieren al menos ocho puntos.")

    indices = np.arange(numero, dtype=float)
    angulos = 2.0 * np.pi * indices / numero
    radios = 1.1 + 0.38 * np.sin(3.0 * angulos) + 0.17 * np.cos(5.0 * angulos)
    return np.column_stack(
        (
            radios * np.cos(angulos) + 0.18 * np.sin(2.0 * angulos),
            0.82 * radios * np.sin(angulos) + 0.12 * np.cos(4.0 * angulos),
        )
    )
```

La función crea un patrón determinista de puntos 2D.

Este patrón actúa como un conjunto de características locales observadas en un lugar.

---

#### Correspondencias sintéticas

```python
def crear_correspondencias_sinteticas(indice_candidato, indice_actual):
    """Crea correspondencias con inliers para x0 y aliasing para x8."""

    indice_candidato = int(indice_candidato)
    indice_actual = int(indice_actual)
    puntos_actuales = crear_puntos_base_correspondencias(44)
    indices = np.arange(len(puntos_actuales), dtype=float)

    ruido_actual = 0.004 * np.column_stack(
        (np.sin(0.73 * indices), np.cos(0.51 * indices))
    )
    puntos_actuales = puntos_actuales + ruido_actual

    if indice_candidato == 0 and indice_actual == NUMERO_POSES - 1:
        transformacion_real = np.array(
            [0.018, -0.012, np.deg2rad(0.18)],
            dtype=float,
        )
        puntos_candidato = transformar_puntos_se2(
            transformacion_real,
            puntos_actuales,
        )
        puntos_candidato += 0.0045 * np.column_stack(
            (np.cos(0.47 * indices), np.sin(0.59 * indices))
        )

        # Ocho correspondencias se convierten en outliers deterministas.
        outlier_indices = np.array([3, 8, 13, 18, 24, 29, 35, 40], dtype=int)
        puntos_candidato[outlier_indices] += np.column_stack(
            (
                0.55 + 0.08 * np.sin(outlier_indices),
                -0.48 + 0.07 * np.cos(outlier_indices),
            )
        )
    else:
        # Un lugar visualmente parecido, pero geométricamente incompatible.
        angulo = 0.83
        puntos_candidato = np.column_stack(
            (
                1.25 * np.sin(1.71 * indices + angulo),
                0.95 * np.cos(1.29 * indices - 0.4),
            )
        )
        puntos_candidato += 0.18 * np.column_stack(
            (np.sin(0.37 * indices), np.cos(0.43 * indices))
        )

    return {
        "source_points": puntos_actuales,
        "target_points": puntos_candidato,
    }
```

Para el candidato verdadero se generan:

```text
44 correspondencias

36 inliers

8 outliers deterministas
```

Los outliers se desplazan de forma controlada.

Para el falso candidato se crea una geometría incompatible aunque su descriptor global sea muy parecido.

---

#### Estimación rígida 2D

```python
def estimar_transformacion_rigida_2d(puntos_origen, puntos_destino):
    """Estima la transformación rígida 2D por SVD."""

    puntos_origen = np.asarray(puntos_origen, dtype=float)
    puntos_destino = np.asarray(puntos_destino, dtype=float)
    if puntos_origen.shape != puntos_destino.shape:
        raise ValueError("Los conjuntos de puntos deben tener la misma forma.")
    if puntos_origen.ndim != 2 or puntos_origen.shape[1] != 2:
        raise ValueError("Los puntos deben tener forma (N, 2).")
    if len(puntos_origen) < 2:
        raise ValueError("Se requieren al menos dos correspondencias.")

    centro_origen = np.mean(puntos_origen, axis=0)
    centro_destino = np.mean(puntos_destino, axis=0)
    origen_centrado = puntos_origen - centro_origen
    destino_centrado = puntos_destino - centro_destino

    matriz = origen_centrado.T @ destino_centrado
    u, _, vt = np.linalg.svd(matriz)
    rotacion = vt.T @ u.T
    if np.linalg.det(rotacion) < 0.0:
        vt[-1] *= -1.0
        rotacion = vt.T @ u.T

    traslacion = centro_destino - rotacion @ centro_origen
    theta = np.arctan2(rotacion[1, 0], rotacion[0, 0])
    return validar_pose(np.array([traslacion[0], traslacion[1], theta]))
```

La transformación se estima mediante SVD.

Primero se calculan los centroides:

$$
\bar p
=
\frac{1}{N}
\sum_i p_i
$$

$$
\bar q
=
\frac{1}{N}
\sum_i q_i
$$

Después:

$$
M
=
\sum_i
(p_i-\bar p)
(q_i-\bar q)^T
$$

La SVD permite obtener una rotación rígida.

La traslación es:

$$
t
=
\bar q-R\bar p
$$

---

#### Error de correspondencias

```python
def calcular_errores_correspondencias(transformacion, origen, destino):
    """Calcula errores euclídeos por correspondencia."""

    predichos = transformar_puntos_se2(transformacion, origen)
    destino = np.asarray(destino, dtype=float)
    return np.linalg.norm(predichos - destino, axis=1)
```

Para cada correspondencia:

$$
p_i
\longleftrightarrow
q_i
$$

se calcula:

$$
e_i
=
\left\|
T p_i-q_i
\right\|_2
$$

Una correspondencia es inlier si:

$$
e_i\le0.065\ \text{m}
$$

---

#### Verificación geométrica mediante RANSAC

```python
def verificar_candidato_geometricamente(
    indice_candidato,
    indice_actual,
    umbral_inlier=UMBRAL_INLIER,
):
    """Ejecuta un RANSAC determinista para aceptar o rechazar un candidato."""

    correspondencias = crear_correspondencias_sinteticas(
        indice_candidato,
        indice_actual,
    )
    origen = correspondencias["source_points"]
    destino = correspondencias["target_points"]

    mejor_mascara = None
    mejor_transformacion = None
    mejor_numero = -1
    mejor_rmse = float("inf")

    # Dos correspondencias bastan para proponer una transformación rígida 2D.
    for i in range(len(origen) - 1):
        for j in range(i + 1, len(origen)):
            if np.linalg.norm(origen[i] - origen[j]) < 0.25:
                continue
            if np.linalg.norm(destino[i] - destino[j]) < 0.25:
                continue

            propuesta = estimar_transformacion_rigida_2d(
                origen[[i, j]],
                destino[[i, j]],
            )
            errores = calcular_errores_correspondencias(
                propuesta,
                origen,
                destino,
            )
            mascara = errores <= float(umbral_inlier)
            numero = int(np.count_nonzero(mascara))
            rmse = (
                float(np.sqrt(np.mean(errores[mascara] ** 2)))
                if numero > 0
                else float("inf")
            )

            if numero > mejor_numero or (
                numero == mejor_numero and rmse < mejor_rmse
            ):
                mejor_numero = numero
                mejor_rmse = rmse
                mejor_mascara = mascara
                mejor_transformacion = propuesta

    if mejor_mascara is None or mejor_numero < 2:
        raise RuntimeError("No se pudo estimar ninguna transformación candidata.")

    refinada = estimar_transformacion_rigida_2d(
        origen[mejor_mascara],
        destino[mejor_mascara],
    )
    errores = calcular_errores_correspondencias(refinada, origen, destino)
    mascara = errores <= float(umbral_inlier)
    numero_inliers = int(np.count_nonzero(mascara))
    fraccion = numero_inliers / len(origen)
    rmse = (
        float(np.sqrt(np.mean(errores[mascara] ** 2)))
        if numero_inliers > 0
        else float("inf")
    )

    aceptado = (
        numero_inliers >= MINIMO_INLIERS
        and fraccion >= MINIMA_FRACCION_INLIERS
        and rmse <= MAXIMO_RMSE_GEOMETRICO
    )

    return {
        "candidate_index": int(indice_candidato),
        "current_index": int(indice_actual),
        "measurement": refinada,
        "errors": errores,
        "inlier_mask": mascara,
        "inliers": numero_inliers,
        "outliers": int(len(origen) - numero_inliers),
        "inlier_ratio": float(fraccion),
        "rmse": rmse,
        "accepted_geometry": bool(aceptado),
        "source_points": origen,
        "target_points": destino,
    }
```

El procedimiento prueba pares de correspondencias.

Cada par genera una transformación candidata.

Después se cuentan los inliers de todo el conjunto.

La mejor hipótesis maximiza:

$$
N_{\mathrm{inliers}}
$$

y, en caso de empate, minimiza el RMSE.

La transformación se refina utilizando todos los inliers.

El candidato se acepta si cumple simultáneamente:

$$
N_{\mathrm{inliers}}
\ge
24
$$

$$
\frac{N_{\mathrm{inliers}}}{N}
\ge
0.55
$$

$$
\operatorname{RMSE}_{\mathrm{geom}}
\le
0.050\ \text{m}
$$

---

#### Evaluación completa de candidatos

```python
def evaluar_candidatos_loop(base_lugares, indice_actual):
    """Combina similitud visual, separación temporal y geometría."""

    candidatos = generar_candidatos_loop(base_lugares, indice_actual)

    # Se garantiza que el alias visual x8 esté presente en la demostración.
    indices = {item["index"] for item in candidatos}
    if INDICE_CANDIDATO_FALSO not in indices:
        entrada = base_lugares[INDICE_CANDIDATO_FALSO]
        candidatos.append(
            {
                "index": INDICE_CANDIDATO_FALSO,
                "name": entrada["name"],
                "similarity": calcular_similitud_lugares(
                    base_lugares[indice_actual]["descriptor"],
                    entrada["descriptor"],
                ),
                "temporal_separation": abs(
                    indice_actual - INDICE_CANDIDATO_FALSO
                ),
                "passes_similarity": True,
            }
        )

    evaluaciones = []
    for candidato in candidatos:
        geometria = verificar_candidato_geometricamente(
            candidato["index"],
            indice_actual,
        )
        evaluacion = dict(candidato)
        evaluacion.update(geometria)
        evaluacion["accepted"] = bool(
            evaluacion["passes_similarity"]
            and evaluacion["temporal_separation"] >= SEPARACION_TEMPORAL_MINIMA
            and evaluacion["accepted_geometry"]
        )
        evaluaciones.append(evaluacion)

    evaluaciones.sort(
        key=lambda item: (
            not item["accepted"],
            -item["similarity"],
            -item["inliers"],
        )
    )

    aceptados = [item for item in evaluaciones if item["accepted"]]
    if len(aceptados) != 1:
        raise ValueError("Debe existir exactamente un cierre verificado.")

    return {
        "candidates": candidatos,
        "evaluations": evaluaciones,
        "accepted": aceptados[0],
        "false_candidate": next(
            item
            for item in evaluaciones
            if item["candidate_index"] == INDICE_CANDIDATO_FALSO
        ),
    }
```

La decisión final combina:

```text
similitud visual

separación temporal

verificación geométrica
```

Un candidato se acepta únicamente si supera las tres pruebas.

Los resultados son:

| Candidato | Similitud | Separación temporal | Inliers | Outliers | Fracción de inliers | RMSE geométrico | Resultado |
|---:|---:|---:|---:|---:|---:|---:|---|
| `x0` | `1.000000000` | `24` | `36` | `8` | `0.818182` | `0.004220624 m` | `aceptado` |
| `x8` | `0.993844783` | `16` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x1` | `0.966024092` | `23` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x2` | `0.916147856` | `22` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |
| `x3` | `0.841527583` | `21` | `3` | `41` | `0.068182` | `0.020569913 m` | `rechazado` |

El candidato verdadero es:


```text
pose:
x0

similitud:
1.000000000

inliers:
36 de 44

RMSE geométrico:
0.004220624 m
```

El alias perceptual destacado es:


```text
pose:
x8

similitud:
0.993844783

inliers:
3

RMSE geométrico:
0.020569913 m

decisión:
rechazado
```

La comparación demuestra:

```text
similitud alta
no implica
geometría válida
```

---

#### Creación del pose graph sin cierre

```python
def crear_pose_graph_base(trayectoria_real, odometria, estimacion_inicial):
    """Crea un pose graph con prior y odometría, todavía sin loop closure."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    estimacion_inicial = validar_trayectoria(
        estimacion_inicial,
        "estimación inicial",
    )
    if trayectoria_real.shape != estimacion_inicial.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR)
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)

    graph = nx.Graph()
    for indice, (pose_real, pose_inicial) in enumerate(
        zip(trayectoria_real, estimacion_inicial)
    ):
        graph.add_node(
            f"x{indice}",
            index=indice,
            node_type="pose",
            dimension=3,
            true_pose=pose_real.copy(),
            initial_estimate=pose_inicial.copy(),
            estimate=pose_inicial.copy(),
            is_prior=indice == 0,
        )

    factor_order = []
    for indice, medicion in enumerate(odometria["measured"], start=1):
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=nombre,
            factor_type="odometry",
            variables=(f"x{indice - 1}", f"x{indice}"),
            measurement=medicion.copy(),
            true_measurement=odometria["ideal"][indice - 1].copy(),
            covariance=cov_odom.copy(),
            information=calcular_matriz_informacion(cov_odom),
            robust_kernel=None,
        )
        factor_order.append(nombre)

    prior = {
        "factor_name": "prior_x0",
        "factor_type": "prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior.copy(),
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    graph.graph.update(
        {
            "prior": prior,
            "variable_order": [f"x{i}" for i in range(len(trayectoria_real))],
            "factor_order": factor_order,
            "state_dimension": 3 * len(trayectoria_real),
            "reference_frame": "x0",
            "has_loop_closure": False,
            "description": "Pose graph con prior y odometría, sin cierre",
        }
    )
    return graph
```

Esta función crea el grafo inicial.

#### Nodos

Cada nodo almacena:

```text
index

node_type = pose

dimension = 3

true_pose

initial_estimate

estimate

is_prior
```

#### Odometría

Se crean veinticuatro aristas:

```text
odom_0_1
odom_1_2
...
odom_23_24
```

Cada factor contiene:

```text
variables

measurement

true_measurement

covariance

information

robust_kernel
```

Las odometrías no utilizan kernel robusto.

#### Prior

El prior fija `x0`.

#### Topología inicial

Antes del loop:

```text
25 nodos

24 aristas binarias

grafo conectado

estructura de árbol

sin cierre de ciclo
```

---

#### Incorporación del loop closure

```python
def añadir_loop_closure(graph, deteccion):
    """Añade al grafo únicamente el candidato verificado."""

    if graph.graph.get("has_loop_closure"):
        raise ValueError("El grafo ya contiene un cierre de ciclo.")

    aceptado = deteccion["accepted"]
    indice_actual = aceptado["current_index"]
    indice_candidato = aceptado["candidate_index"]
    if graph.has_edge(f"x{indice_actual}", f"x{indice_candidato}"):
        raise ValueError("El cierre coincide con una arista ya existente.")

    cov_loop = crear_covarianza_diagonal(SIGMAS_CIERRE)
    nombre = f"loop_{indice_actual}_{indice_candidato}"
    graph.add_edge(
        f"x{indice_actual}",
        f"x{indice_candidato}",
        factor_name=nombre,
        factor_type="loop_closure",
        variables=(f"x{indice_actual}", f"x{indice_candidato}"),
        measurement=aceptado["measurement"].copy(),
        true_measurement=np.zeros(3, dtype=float),
        covariance=cov_loop.copy(),
        information=calcular_matriz_informacion(cov_loop),
        robust_kernel={"type": "huber", "delta": DELTA_HUBER_LOOP},
        similarity=aceptado["similarity"],
        inliers=aceptado["inliers"],
        outliers=aceptado["outliers"],
        geometric_rmse=aceptado["rmse"],
    )
    graph.graph["factor_order"].append(nombre)
    graph.graph["has_loop_closure"] = True
    graph.graph["loop_factor_name"] = nombre
    graph.graph["description"] = "Pose graph con cierre de ciclo verificado"
    return nombre
```

Solo se añade el candidato aceptado.

La arista conecta:

$$
x_{24}
\longleftrightarrow
x_0
$$

El factor almacena:

```text
factor_name

factor_type = loop_closure

variables

measurement

true_measurement

covariance

information

kernel Huber

similitud

inliers

outliers

RMSE geométrico
```

El kernel robusto utiliza:

$$
\delta=15
$$

Después de añadir la arista:

```text
25 nodos

25 aristas binarias

1 ciclo

1 loop closure verificado
```

---

#### Extracción y actualización de estimaciones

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

```python
def actualizar_estimaciones_grafo(graph, poses):
    """Copia una trayectoria al atributo estimate de cada nodo."""

    poses = validar_trayectoria(poses, "poses")
    if len(poses) != len(graph.graph["variable_order"]):
        raise ValueError("El número de poses no coincide con el grafo.")
    for nombre, pose in zip(graph.graph["variable_order"], poses):
        graph.nodes[nombre]["estimate"] = pose.copy()
```

Estas funciones permiten conservar y recuperar:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada
```

---

#### Recuperación de factores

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

El prior se obtiene de los metadatos del grafo.

Las restricciones binarias se recuperan mediante su nombre estable.

---

#### Residuos del grafo

```python
def calcular_residuo_prior(pose, medicion):
    """Calcula el error geométrico de un prior."""

    return calcular_movimiento_relativo(medicion, pose)
```

```python
def calcular_prediccion_relativa(pose_origen, pose_destino):
    """Predice la medición relativa entre dos poses."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

```python
def calcular_residuo_relativo(pose_origen, pose_destino, medicion):
    """Calcula z⁻¹ ⊕ (x_i⁻¹ ⊕ x_j)."""

    prediccion = calcular_prediccion_relativa(pose_origen, pose_destino)
    return calcular_movimiento_relativo(medicion, prediccion)
```

```python
def calcular_residuo_factor(graph, factor_name, poses):
    """Calcula el residuo de un prior, odometría o cierre de ciclo."""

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

El prior utiliza:

$$
e_0
=
z_0^{-1}\oplus x_0
$$

La predicción relativa es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo de odometría o loop es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

La función general distingue:

```text
prior

odometry

loop_closure
```

---

#### Peso robusto de Huber

```python
def calcular_peso_huber(residuo, informacion, delta=DELTA_HUBER_LOOP):
    """Calcula el peso IRLS asociado a un kernel de Huber."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    if delta <= 0.0 or not np.isfinite(delta):
        raise ValueError("delta debe ser positivo y finito.")

    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta or norma <= 1e-12:
        return 1.0
    return float(delta / norma)
```

Primero se calcula el error de Mahalanobis:

$$
s
=
e^T\Omega e
$$

Si:

$$
\sqrt{s}\le\delta
$$

el peso es:

$$
w=1
$$

Para residuos mayores:

$$
w
=
\frac{\delta}{\sqrt{s}}
$$

El candidato falso tendría un peso hipotético de:


$$
w_{\mathrm{falso}}
=
0.064204211
$$

Esto ilustra cómo un kernel robusto reduce la influencia de un factor extremo.

---

#### Coste robusto de Huber

```python
def calcular_coste_huber(residuo, informacion, delta=DELTA_HUBER_LOOP):
    """Calcula el coste de Huber a partir de la norma de Mahalanobis."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta:
        return 0.5 * norma**2
    return float(delta * (norma - 0.5 * delta))
```

La contribución del factor es:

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

---

#### Jacobianos locales numéricos

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    poses,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula bloques jacobianos con diferencias centrales."""

    poses = validar_trayectoria(poses, "poses")
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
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
                poses[indice_pose], delta
            )
            poses_menos[indice_pose] = aplicar_incremento_local(
                poses[indice_pose], -delta
            )

            residuo_mas = calcular_residuo_factor(
                graph, factor_name, poses_mas
            )
            residuo_menos = calcular_residuo_factor(
                graph, factor_name, poses_menos
            )
            diferencia = residuo_mas - residuo_menos
            diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

Los bloques se calculan mediante diferencias centrales:

$$
\frac{\partial e}
{\partial\Delta x_{i,k}}
\approx
\frac{
e(x_i\oplus\varepsilon_k)
-
e(x_i\oplus(-\varepsilon_k))
}{
2\varepsilon
}
$$

con:

$$
\varepsilon=10^{-7}
$$

---

#### Ensamblaje del sistema global

```python
def ensamblar_sistema(graph, poses, incluir_prior=True, usar_robustez=True):
    """Ensambla e, J, Omega efectiva, H, g y el coste global."""

    poses = validar_trayectoria(poses, "poses")
    orden_variables = graph.graph["variable_order"]
    factores = list(graph.graph["factor_order"])
    if incluir_prior:
        factores = ["prior_x0"] + factores

    numero_filas = 3 * len(factores)
    numero_columnas = 3 * len(orden_variables)
    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion = np.zeros((numero_filas, numero_filas), dtype=float)
    indices = {
        nombre: indice
        for indice, nombre in enumerate(orden_variables)
    }
    factor_slices = {}
    robust_weights = {}
    cost_by_type = {"prior": 0.0, "odometry": 0.0, "loop_closure": 0.0}

    for indice_factor, factor_name in enumerate(factores):
        filas = slice(3 * indice_factor, 3 * indice_factor + 3)
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, poses)
        residual[filas] = residuo

        peso = 1.0
        kernel = factor.get("robust_kernel")
        if usar_robustez and kernel and kernel.get("type") == "huber":
            peso = calcular_peso_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
            coste_factor = calcular_coste_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
        else:
            coste_factor = 0.5 * float(
                residuo.T @ factor["information"] @ residuo
            )

        informacion[filas, filas] = peso * factor["information"]
        robust_weights[factor_name] = peso
        cost_by_type[factor["factor_type"]] += coste_factor

        bloques = calcular_jacobianos_locales_numericos(
            graph, factor_name, poses
        )
        for variable, bloque in bloques.items():
            columna = 3 * indices[variable]
            jacobiano[filas, columna : columna + 3] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion @ jacobiano
    gradiente = jacobiano.T @ informacion @ residual
    coste = float(sum(cost_by_type.values()))

    return {
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "cost_by_type": cost_by_type,
        "robust_weights": robust_weights,
    }
```

El sistema final tiene:

$$
X\in\mathbb{R}^{75}
$$

porque:

$$
25\cdot3=75
$$

Los factores son:

```text
1 prior

24 odometrías

1 loop closure
```

Por tanto:

$$
e\in\mathbb{R}^{78}
$$

y:

$$
J\in\mathbb{R}^{78\times75}
$$

La función construye:

$$
H=J^T\Omega_{\mathrm{efectiva}}J
$$

$$
g=J^T\Omega_{\mathrm{efectiva}}e
$$

El coste se separa por tipo:

```text
prior

odometry

loop_closure
```

La información efectiva del loop es:

$$
\Omega_{\mathrm{loop}}^{\mathrm{efectiva}}
=
w_{\mathrm{loop}}
\Omega_{\mathrm{loop}}
$$

---

#### Coste total

```python
def calcular_coste_total(graph, poses):
    """Calcula el coste robusto ponderado del pose graph."""

    return float(ensamblar_sistema(graph, poses)["cost"])
```

El coste inicial es:


$$
F_{\mathrm{inicial}}
=
142.091399456591
$$

El coste final es:


$$
F_{\mathrm{final}}
=
0.338214553252
$$

---

#### Aplicación del incremento global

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

El vector:

$$
\Delta X
=
\begin{bmatrix}
\Delta x_0\\
\Delta x_1\\
\vdots\\
\Delta x_{24}
\end{bmatrix}
$$

se divide en bloques de tres componentes.

Todas las poses se actualizan, no solo la última.

---

#### Error de cierre

```python
def calcular_error_cierre(graph, poses):
    """Calcula el residuo y las magnitudes del cierre aceptado."""

    factor_name = graph.graph.get("loop_factor_name")
    if factor_name is None:
        pose_final = validar_trayectoria(poses)[-1]
        pose_inicial = validar_trayectoria(poses)[0]
        residuo = calcular_movimiento_relativo(pose_final, pose_inicial)
    else:
        residuo = calcular_residuo_factor(graph, factor_name, poses)

    return {
        "residual": residuo,
        "translation": float(np.linalg.norm(residuo[:2])),
        "orientation_deg": float(np.rad2deg(abs(residuo[2]))),
    }
```

Antes de existir una arista, la función compara directamente la pose final con la inicial.

Después de añadir el factor utiliza su residuo.

La reducción es:


```text
error de cierre inicial:
0.580529676 m

error de cierre final:
0.000419975 m

error angular inicial:
7.920019946°

error angular final:
0.072837686°
```

---

#### Métricas respecto al ground truth

```python
def calcular_metricas_trayectoria(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación respecto al ground truth."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria = validar_trayectoria(trayectoria, "trayectoria")
    if trayectoria_real.shape != trayectoria.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")

    errores_posicion = np.linalg.norm(
        trayectoria[:, :2] - trayectoria_real[:, :2], axis=1
    )
    errores_angulo = np.array(
        [
            normalizar_angulo(estimada - real)
            for real, estimada in zip(
                trayectoria_real[:, 2], trayectoria[:, 2]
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

El RMSE de posición es:

$$
\operatorname{RMSE}_p
=
\sqrt{
\frac{1}{N}
\sum_i
\left\|
p_i-p_i^{\mathrm{real}}
\right\|_2^2
}
$$

La comparación es:

| Métrica | Antes del loop | Después de optimizar |
|---|---:|---:|
| RMSE de posición | `0.403562868 m` | `0.096010590 m` |
| MAE de posición | `0.348693616 m` | `0.087405009 m` |
| Error máximo de posición | `0.631875688 m` | `0.138950973 m` |
| RMSE angular | `4.510797919°` | `0.297890121°` |
| Error angular máximo | `7.719125503°` | `0.544296422°` |

#### Evolución de poses seleccionadas

| Pose | Posición real | Posición inicial | Posición optimizada | Error inicial | Error final |
|---:|---|---|---|---:|---:|
| `0` | `(0.0000, 0.0000)` | `(0.0000, 0.0000)` | `(-0.0000, 0.0000)` | `0.000000 m` | `0.000000 m` |
| `4` | `(-1.3473, 3.2571)` | `(-1.4206, 3.2734)` | `(-1.4094, 3.2974)` | `0.075102 m` | `0.074020 m` |
| `8` | `(-7.8527, 3.2571)` | `(-7.9849, 2.9948)` | `(-7.9906, 3.2720)` | `0.293734 m` | `0.138761 m` |
| `12` | `(-9.2000, 0.0000)` | `(-9.0892, -0.3597)` | `(-9.3244, -0.0089)` | `0.376409 m` | `0.124734 m` |
| `16` | `(-7.8527, -3.2571)` | `(-7.4565, -3.5090)` | `(-7.9578, -3.2850)` | `0.469440 m` | `0.108760 m` |
| `20` | `(-1.3473, -3.2571)` | `(-0.8866, -2.8847)` | `(-1.3625, -3.3297)` | `0.592362 m` | `0.074189 m` |
| `24` | `(0.0000, 0.0000)` | `(0.0446, 0.5580)` | `(-0.0108, -0.0189)` | `0.559798 m` | `0.021759 m` |

---

#### Rango y libertad de gauge

```python
def analizar_rango_y_gauge(graph, poses):
    """Compara el rango del jacobiano con y sin prior."""

    con_prior = ensamblar_sistema(graph, poses, incluir_prior=True)["jacobian"]
    sin_prior = ensamblar_sistema(graph, poses, incluir_prior=False)["jacobian"]
    rango_con = int(np.linalg.matrix_rank(con_prior, tol=1e-7))
    rango_sin = int(np.linalg.matrix_rank(sin_prior, tol=1e-7))
    dimension = con_prior.shape[1]
    return {
        "with_prior": {
            "rank": rango_con,
            "nullity": dimension - rango_con,
            "shape": con_prior.shape,
        },
        "without_prior": {
            "rank": rango_sin,
            "nullity": dimension - rango_sin,
            "shape": sin_prior.shape,
        },
    }
```

Sin prior permanecen tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

| Sistema | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(75, 75)` | `72` | `3` |
| Con prior | `(78, 75)` | `75` | `0` |

---

#### Resolución de Levenberg-Marquardt

```python
def resolver_incremento_lm(hessiana, gradiente, damping):
    """Resuelve el sistema amortiguado de Levenberg-Marquardt."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = np.asarray(gradiente, dtype=float)
    damping = float(damping)
    if hessiana.shape[0] != hessiana.shape[1]:
        raise ValueError("La Hessiana debe ser cuadrada.")
    if gradiente.shape != (hessiana.shape[0],):
        raise ValueError("El gradiente tiene una dimensión incorrecta.")
    if not np.isfinite(damping) or damping <= 0.0:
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

Se resuelve:

$$
\left(
H+\lambda D
\right)
\Delta X
=
-g
$$

sin calcular explícitamente la inversa de la Hessiana.

---

#### Optimización robusta

```python
def optimizar_pose_graph(graph, poses_iniciales, max_iteraciones=MAX_ITERACIONES):
    """Optimiza el pose graph con Levenberg-Marquardt y Huber en el loop."""

    poses = validar_trayectoria(poses_iniciales, "poses iniciales")
    damping = LAMBDA_INICIAL
    history = []
    converged = False

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, poses)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(12):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(poses, incremento)
            sistema_candidato = ensamblar_sistema(graph, candidato)
            coste_candidato = sistema_candidato["cost"]

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "poses_before": poses.copy(),
                "poses_candidate": candidato.copy(),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": coste_candidato < coste_antes,
                "loop_weight_before": sistema["robust_weights"].get(
                    graph.graph.get("loop_factor_name"), 1.0
                ),
            }

            if coste_candidato < coste_antes:
                poses = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, poses)
        metricas = calcular_metricas_trayectoria(
            obtener_estimaciones(graph, "true_pose"),
            poses,
        )
        cierre = calcular_error_cierre(graph, poses)
        mejor_intento.update(
            {
                "poses_after": poses.copy(),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "rmse_after": metricas["position_rmse"],
                "closure_after": cierre["translation"],
                "closure_angle_after_deg": cierre["orientation_deg"],
                "loop_weight_after": sistema_despues["robust_weights"].get(
                    graph.graph.get("loop_factor_name"), 1.0
                ),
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
        "initial_poses": validar_trayectoria(poses_iniciales),
        "optimized_poses": poses,
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, poses),
    }
```

Cada iteración:

```text
ensambla el sistema

calcula el peso robusto del loop

resuelve un incremento

crea una trayectoria candidata

evalúa el coste robusto

acepta si el coste disminuye

actualiza el damping

comprueba convergencia
```

La historia es:

| Iteración | Coste antes | Coste después | RMSE | Cierre | Peso del loop | $\lambda$ | Norma del paso | Aceptada |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `1` | `142.091399456591` | `2.429965630581` | `0.158127494 m` | `0.080531020 m` | `1.000000000` | `0.001` | `1.79818526629` | `sí` |
| `2` | `2.429965630581` | `0.342110459980` | `0.099652113 m` | `0.000821290 m` | `1.000000000` | `0.00032` | `0.611613486522` | `sí` |
| `3` | `0.342110459980` | `0.338233873416` | `0.096142342 m` | `0.000436168 m` | `1.000000000` | `0.0001024` | `0.121445989456` | `sí` |
| `4` | `0.338233873416` | `0.338214564248` | `0.096012954 m` | `0.000420330 m` | `1.000000000` | `3.2768e-05` | `0.0091006111535` | `sí` |
| `5` | `0.338214564248` | `0.338214553253` | `0.096010603 m` | `0.000419977 m` | `1.000000000` | `1.048576e-05` | `0.000220754546096` | `sí` |
| `6` | `0.338214553253` | `0.338214553252` | `0.096010590 m` | `0.000419975 m` | `1.000000000` | `3.3554432e-06` | `1.71437543721e-06` | `sí` |

La primera iteración corrige la mayor parte de la deriva.

Las iteraciones siguientes refinan la trayectoria y llevan el peso del cierre verificado hasta uno.

---

#### Construcción del resultado completo

```python
def crear_resultado_loop_closure():
    """Simula detección, verificación, inserción del loop y optimización."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )

    base_lugares = crear_base_lugares(trayectoria_real)
    deteccion = evaluar_candidatos_loop(base_lugares, len(trayectoria_real) - 1)

    graph = crear_pose_graph_base(
        trayectoria_real,
        odometria,
        trayectoria_inicial,
    )
    graph_before_loop = graph.copy()
    graph_before_loop.graph = dict(graph.graph)

    # Antes de insertar el loop, el coste de la cadena es casi cero.
    sistema_sin_loop = ensamblar_sistema(graph, trayectoria_inicial)
    cierre_geometrico_inicial = {
        "residual": calcular_movimiento_relativo(
            trayectoria_inicial[-1], trayectoria_inicial[0]
        )
    }
    cierre_geometrico_inicial["translation"] = float(
        np.linalg.norm(cierre_geometrico_inicial["residual"][:2])
    )
    cierre_geometrico_inicial["orientation_deg"] = float(
        np.rad2deg(abs(cierre_geometrico_inicial["residual"][2]))
    )

    loop_factor_name = añadir_loop_closure(graph, deteccion)
    sistema_inicial = ensamblar_sistema(graph, trayectoria_inicial)
    metricas_iniciales = calcular_metricas_trayectoria(
        trayectoria_real,
        trayectoria_inicial,
    )
    cierre_inicial = calcular_error_cierre(graph, trayectoria_inicial)

    optimizacion = optimizar_pose_graph(graph, trayectoria_inicial)
    trayectoria_optimizada = optimizacion["optimized_poses"]
    actualizar_estimaciones_grafo(graph, trayectoria_optimizada)

    sistema_final = optimizacion["final_system"]
    metricas_finales = calcular_metricas_trayectoria(
        trayectoria_real,
        trayectoria_optimizada,
    )
    cierre_final = calcular_error_cierre(graph, trayectoria_optimizada)
    gauge = analizar_rango_y_gauge(graph, trayectoria_optimizada)

    # Peso que recibiría el candidato falso si se insertara erróneamente.
    falso = deteccion["false_candidate"]
    informacion_loop = calcular_matriz_informacion(
        crear_covarianza_diagonal(SIGMAS_CIERRE)
    )
    residuo_falso = calcular_residuo_relativo(
        trayectoria_inicial[-1],
        trayectoria_inicial[falso["candidate_index"]],
        falso["measurement"],
    )
    falso["hypothetical_robust_weight"] = calcular_peso_huber(
        residuo_falso,
        informacion_loop,
        DELTA_HUBER_LOOP,
    )

    return {
        "graph_before_loop": graph_before_loop,
        "graph": graph,
        "true_trajectory": trayectoria_real,
        "initial_trajectory": trayectoria_inicial,
        "optimized_trajectory": trayectoria_optimizada,
        "odometry": odometria,
        "place_database": base_lugares,
        "detection": deteccion,
        "loop_factor_name": loop_factor_name,
        "system_without_loop": sistema_sin_loop,
        "initial_system": sistema_inicial,
        "final_system": sistema_final,
        "initial_metrics": metricas_iniciales,
        "final_metrics": metricas_finales,
        "geometric_initial_closure": cierre_geometrico_inicial,
        "initial_closure": cierre_inicial,
        "final_closure": cierre_final,
        "optimization": optimizacion,
        "gauge": gauge,
    }
```

Esta función coordina:

```text
trayectoria real

odometría

base de lugares

detección de candidatos

verificación geométrica

pose graph sin loop

incorporación del cierre

sistema inicial

optimización

métricas finales

gauge

peso hipotético del falso candidato
```

---

#### Estados didácticos

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    visible_pose_count=0,
    visible_odometry_count=0,
    show_true=True,
    show_initial=False,
    show_prior=False,
    show_database=False,
    show_candidates=False,
    active_candidate=None,
    show_matches=False,
    show_loop=False,
    show_current=False,
    current_poses=None,
    iteration=None,
    cost=None,
    rmse=None,
    closure_error=None,
    damping=None,
    step_norm=None,
    loop_weight=None,
    accepted=None,
    show_history=False,
    show_connections=False,
):
    """Crea un estado autocontenido para el visualizador."""

    return {
        "phase": str(phase),
        "message": str(message),
        "visible_pose_count": int(visible_pose_count),
        "visible_odometry_count": int(visible_odometry_count),
        "show_true": bool(show_true),
        "show_initial": bool(show_initial),
        "show_prior": bool(show_prior),
        "show_database": bool(show_database),
        "show_candidates": bool(show_candidates),
        "active_candidate": active_candidate,
        "show_matches": bool(show_matches),
        "show_loop": bool(show_loop),
        "show_current": bool(show_current),
        "current_poses": (
            None
            if current_poses is None
            else np.asarray(current_poses, dtype=float).copy()
        ),
        "iteration": None if iteration is None else int(iteration),
        "cost": None if cost is None else float(cost),
        "rmse": None if rmse is None else float(rmse),
        "closure_error": (
            None if closure_error is None else float(closure_error)
        ),
        "damping": None if damping is None else float(damping),
        "step_norm": None if step_norm is None else float(step_norm),
        "loop_weight": None if loop_weight is None else float(loop_weight),
        "accepted": accepted,
        "show_history": bool(show_history),
        "show_connections": bool(show_connections),
    }
```

```python
def interpolar_trayectorias(origen, destino, alpha):
    """Interpola posiciones y orientaciones por el camino angular corto."""

    origen = validar_trayectoria(origen, "origen")
    destino = validar_trayectoria(destino, "destino")
    alpha = float(alpha)
    if origen.shape != destino.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha debe pertenecer a [0, 1].")

    resultado = (1.0 - alpha) * origen + alpha * destino
    for indice in range(len(resultado)):
        diferencia = normalizar_angulo(destino[indice, 2] - origen[indice, 2])
        resultado[indice, 2] = normalizar_angulo(
            origen[indice, 2] + alpha * diferencia
        )
    return resultado
```

```python
def crear_estados_animacion(resultado):
    """Crea la secuencia completa de detección y corrección del loop."""

    inicial = resultado["initial_trajectory"]
    optimizada = resultado["optimized_trajectory"]
    numero_poses = len(inicial)
    numero_odometrias = numero_poses - 1
    aceptado = resultado["detection"]["accepted"]
    falso = resultado["detection"]["false_candidate"]
    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Loop closure: reconocer un lugar, verificarlo y añadir una nueva restricción.",
        repeat=3,
        show_true=True,
    )

    for count in range(1, numero_poses + 1):
        add(
            "odometry_build",
            "La odometría construye la trayectoria pose a pose y acumula deriva.",
            visible_pose_count=count,
            visible_odometry_count=max(0, count - 1),
            show_true=True,
            show_initial=True,
            show_prior=True,
        )

    add(
        "drift",
        "El robot ha vuelto físicamente al inicio, pero la odometría no cierra.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        current_poses=inicial,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
    )

    add(
        "database",
        "La observación actual se compara con la base de keyframes anteriores.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
    )

    add(
        "candidates",
        "La similitud visual propone candidatos, pero todavía no crea aristas.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
    )

    add(
        "false_candidate",
        "x8 es visualmente parecido, pero sus correspondencias no son coherentes.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=falso["candidate_index"],
        show_matches=True,
        accepted=False,
    )

    add(
        "true_candidate",
        "x0 supera similitud, separación temporal y verificación geométrica.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_matches=True,
        accepted=True,
    )

    add(
        "loop_added",
        "La transformación verificada se convierte en la arista x24 → x0.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_loop=True,
        cost=resultado["initial_system"]["cost"],
        rmse=resultado["initial_metrics"]["position_rmse"],
        closure_error=resultado["initial_closure"]["translation"],
        loop_weight=resultado["initial_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
    )

    for entry in resultado["optimization"]["history"]:
        for alpha in (0.0, 0.25, 0.50, 0.75, 1.0):
            poses_interpoladas = interpolar_trayectorias(
                entry["poses_before"],
                entry["poses_after"],
                alpha,
            )
            sistema = ensamblar_sistema(resultado["graph"], poses_interpoladas)
            metricas = calcular_metricas_trayectoria(
                resultado["true_trajectory"],
                poses_interpoladas,
            )
            cierre = calcular_error_cierre(resultado["graph"], poses_interpoladas)
            add(
                "optimization",
                "La optimización redistribuye la inconsistencia por todas las poses.",
                visible_pose_count=numero_poses,
                visible_odometry_count=numero_odometrias,
                show_true=True,
                show_initial=True,
                show_prior=True,
                show_candidates=True,
                active_candidate=aceptado["candidate_index"],
                show_loop=True,
                show_current=True,
                current_poses=poses_interpoladas,
                iteration=entry["iteration"] + 1,
                cost=sistema["cost"],
                rmse=metricas["position_rmse"],
                closure_error=cierre["translation"],
                damping=entry["damping"],
                step_norm=entry["step_norm"],
                loop_weight=sistema["robust_weights"].get(
                    resultado["loop_factor_name"], 1.0
                ),
                accepted=entry["accepted"],
                show_history=True,
            )

    add(
        "robustness",
        "Un kernel robusto limita la influencia de un cierre con residuo extremo.",
        repeat=4,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=falso["candidate_index"],
        show_matches=True,
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=falso["hypothetical_robust_weight"],
        accepted=False,
        show_history=True,
    )

    add(
        "comparison",
        "Antes y después: el cierre reduce deriva, RMSE y error de cierre.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=resultado["final_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
        accepted=True,
        show_history=True,
    )

    add(
        "summary",
        "Reconocimiento propone; geometría verifica; el loop añade coherencia global.",
        repeat=5,
        visible_pose_count=numero_poses,
        visible_odometry_count=numero_odometrias,
        show_true=True,
        show_initial=True,
        show_prior=True,
        show_database=True,
        show_candidates=True,
        active_candidate=aceptado["candidate_index"],
        show_matches=True,
        show_loop=True,
        show_current=True,
        current_poses=optimizada,
        iteration=resultado["optimization"]["iterations"],
        cost=resultado["final_system"]["cost"],
        rmse=resultado["final_metrics"]["position_rmse"],
        closure_error=resultado["final_closure"]["translation"],
        loop_weight=resultado["final_system"]["robust_weights"][
            resultado["loop_factor_name"]
        ],
        accepted=True,
        show_history=True,
        show_connections=True,
    )

    for step, state in enumerate(states, start=1):
        state["step"] = step
        state["total_steps"] = len(states)

    return states
```

La secuencia contiene:

```text
introducción

construcción de la odometría

deriva final

consulta de la base

aparición de candidatos

rechazo de x8

aceptación de x0

incorporación de la arista x24–x0

seis iteraciones interpoladas

explicación de robustez

comparación final

resumen
```

El número total de estados es:


```text
100
```

Estas funciones preparan los datos de cada paso sin mezclar la lógica matemática del experimento con su representación visual.

---

#### Validación de la detección

```python
def validar_deteccion_loop(resultado):
    """Comprueba recuperación, falso candidato y verificación geométrica."""

    deteccion = resultado["detection"]
    aceptado = deteccion["accepted"]
    falso = deteccion["false_candidate"]

    if aceptado["candidate_index"] != 0:
        raise ValueError("El lugar revisitado correcto debe ser x0.")
    if not aceptado["accepted"]:
        raise ValueError("El candidato verdadero debe aceptarse.")
    if aceptado["similarity"] < UMBRAL_SIMILITUD:
        raise ValueError("El candidato verdadero debe superar la similitud.")
    if aceptado["inliers"] < MINIMO_INLIERS:
        raise ValueError("El candidato verdadero necesita suficientes inliers.")
    if aceptado["rmse"] > MAXIMO_RMSE_GEOMETRICO:
        raise ValueError("El error geométrico del cierre es excesivo.")

    if falso["candidate_index"] != INDICE_CANDIDATO_FALSO:
        raise ValueError("No se ha conservado el candidato falso previsto.")
    if falso["accepted"]:
        raise ValueError("El candidato falso debe rechazarse.")
    if falso["similarity"] < UMBRAL_SIMILITUD:
        raise ValueError("El candidato falso debe ilustrar aliasing visual.")
    if falso["accepted_geometry"]:
        raise ValueError("La geometría debe rechazar el alias visual.")
```

Se comprueba que:

```text
x0 sea el candidato verdadero

x0 supere el umbral visual

x0 tenga suficientes inliers

x0 tenga RMSE geométrico bajo

x8 conserve similitud visual alta

x8 sea rechazado geométricamente
```

---

#### Validación del grafo

```python
def validar_grafo(resultado):
    """Comprueba la topología antes y después del loop closure."""

    antes = resultado["graph_before_loop"]
    despues = resultado["graph"]
    if antes.number_of_nodes() != NUMERO_POSES:
        raise ValueError("Debe existir un nodo por pose.")
    if antes.number_of_edges() != NUMERO_POSES - 1:
        raise ValueError("Antes del loop solo debe existir la cadena odométrica.")
    if not nx.is_tree(antes):
        raise ValueError("Antes del loop el grafo debe ser un árbol.")
    if despues.number_of_edges() != NUMERO_POSES:
        raise ValueError("Después del loop debe existir una arista adicional.")
    if nx.is_tree(despues):
        raise ValueError("Después del loop debe existir un ciclo.")
    if not despues.graph.get("has_loop_closure"):
        raise ValueError("El grafo debe marcar la presencia del cierre.")

    tipos = [datos["factor_type"] for _, _, datos in despues.edges(data=True)]
    if tipos.count("odometry") != NUMERO_POSES - 1:
        raise ValueError("Falta alguna odometría.")
    if tipos.count("loop_closure") != 1:
        raise ValueError("Debe existir exactamente un loop closure.")
```

Antes del loop debe existir un árbol.

Después debe existir exactamente una arista adicional y un ciclo.

También se comprueba que el único cierre conecte `x24` con `x0`.

---

#### Validación del sistema

```python
def validar_sistema(resultado):
    """Valida dimensiones, simetría, ensamblaje y gauge."""

    graph = resultado["graph"]
    poses = resultado["optimized_trajectory"]
    sistema = ensamblar_sistema(graph, poses)
    dimension_estado = 3 * NUMERO_POSES
    dimension_residuo = 3 * (1 + graph.number_of_edges())

    if sistema["jacobian"].shape != (dimension_residuo, dimension_estado):
        raise ValueError("El jacobiano tiene una dimensión incorrecta.")
    if sistema["hessian"].shape != (dimension_estado, dimension_estado):
        raise ValueError("La Hessiana tiene una dimensión incorrecta.")
    if not np.allclose(sistema["hessian"], sistema["hessian"].T, atol=1e-8):
        raise ValueError("La Hessiana debe ser simétrica.")
    if not np.allclose(
        sistema["hessian"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["jacobian"],
        atol=1e-8,
    ):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(
        sistema["gradient"],
        sistema["jacobian"].T
        @ sistema["information"]
        @ sistema["residual"],
        atol=1e-8,
    ):
        raise ValueError("g no coincide con JᵀΩe.")

    gauge = resultado["gauge"]
    if gauge["without_prior"]["nullity"] != 3:
        raise ValueError("Sin prior deben quedar tres libertades de gauge.")
    if gauge["with_prior"]["nullity"] != 0:
        raise ValueError("Con prior el sistema debe tener rango completo.")
```

Se validan:

$$
J\in\mathbb{R}^{78\times75}
$$

$$
H\in\mathbb{R}^{75\times75}
$$

$$
H=H^T
$$

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

También se confirma:

```text
sin prior:
nulidad 3

con prior:
nulidad 0
```

---

#### Validación de la optimización

```python
def validar_optimizacion(resultado):
    """Comprueba la mejora tras insertar el loop closure."""

    coste_inicial = resultado["initial_system"]["cost"]
    coste_final = resultado["final_system"]["cost"]
    rmse_inicial = resultado["initial_metrics"]["position_rmse"]
    rmse_final = resultado["final_metrics"]["position_rmse"]
    cierre_inicial = resultado["initial_closure"]["translation"]
    cierre_final = resultado["final_closure"]["translation"]

    if not coste_final < coste_inicial:
        raise ValueError("El coste final debe ser menor.")
    if not rmse_final < rmse_inicial:
        raise ValueError("El RMSE final debe ser menor.")
    if not cierre_final < cierre_inicial:
        raise ValueError("El error de cierre debe reducirse.")
    if cierre_final > 0.20 * cierre_inicial:
        raise ValueError("La mejora del cierre debe ser claramente visible.")

    history = resultado["optimization"]["history"]
    if not history:
        raise ValueError("Debe existir al menos una iteración.")
    accepted_costs = [entry["cost_after"] for entry in history if entry["accepted"]]
    if any(b >= a for a, b in zip(accepted_costs, accepted_costs[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

La solución debe satisfacer:

$$
F_{\mathrm{final}}
<
F_{\mathrm{inicial}}
$$

$$
\operatorname{RMSE}_{\mathrm{final}}
<
\operatorname{RMSE}_{\mathrm{inicial}}
$$

$$
e_{\mathrm{cierre}}^{\mathrm{final}}
<
e_{\mathrm{cierre}}^{\mathrm{inicial}}
$$

Los costes aceptados deben disminuir estrictamente.

---

#### Validación completa

```python
def validar_resultados(resultado, states):
    """Ejecuta todas las validaciones matemáticas y didácticas."""

    validar_deteccion_loop(resultado)
    validar_grafo(resultado)
    validar_sistema(resultado)
    validar_optimizacion(resultado)

    if len(states) < 80:
        raise ValueError("La animación debe contener al menos ochenta estados.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen.")
    if not states[-1]["show_loop"] or not states[-1]["show_current"]:
        raise ValueError("El estado final debe mostrar loop y trayectoria corregida.")
    if not any(state["phase"] == "false_candidate" for state in states):
        raise ValueError("Debe mostrarse el candidato falso rechazado.")

    aceptado = resultado["detection"]["accepted"]
    falso = resultado["detection"]["false_candidate"]
    gauge = resultado["gauge"]
    return {
        "pose_count": resultado["graph"].number_of_nodes(),
        "odometry_count": NUMERO_POSES - 1,
        "loop_count": 1,
        "candidate_count": len(resultado["detection"]["evaluations"]),
        "accepted_candidate": aceptado["candidate_index"],
        "accepted_similarity": aceptado["similarity"],
        "accepted_inliers": aceptado["inliers"],
        "accepted_outliers": aceptado["outliers"],
        "accepted_inlier_ratio": aceptado["inlier_ratio"],
        "accepted_geometric_rmse": aceptado["rmse"],
        "false_candidate": falso["candidate_index"],
        "false_similarity": falso["similarity"],
        "false_inliers": falso["inliers"],
        "false_robust_weight": falso["hypothetical_robust_weight"],
        "state_count": len(states),
        "iterations": resultado["optimization"]["iterations"],
        "converged": resultado["optimization"]["converged"],
        "initial_cost": resultado["initial_system"]["cost"],
        "final_cost": resultado["final_system"]["cost"],
        "initial_rmse": resultado["initial_metrics"]["position_rmse"],
        "final_rmse": resultado["final_metrics"]["position_rmse"],
        "initial_closure": resultado["initial_closure"]["translation"],
        "final_closure": resultado["final_closure"]["translation"],
        "initial_angle_rmse_deg": resultado["initial_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_metrics"]["orientation_rmse_deg"],
        "initial_loop_weight": resultado["initial_system"]["robust_weights"][resultado["loop_factor_name"]],
        "final_loop_weight": resultado["final_system"]["robust_weights"][resultado["loop_factor_name"]],
        "rank_without_prior": gauge["without_prior"]["rank"],
        "nullity_without_prior": gauge["without_prior"]["nullity"],
        "rank_with_prior": gauge["with_prior"]["rank"],
        "nullity_with_prior": gauge["with_prior"]["nullity"],
        "jacobian_shape": resultado["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_system"]["hessian"].shape,
    }
```

El resumen validado es:

| Magnitud | Resultado |
|---|---:|
| Poses | `25` |
| Odometrías | `24` |
| Loops | `1` |
| Candidatos | `5` |
| Candidato aceptado | `x0` |
| Similitud aceptada | `1.000000000` |
| Inliers aceptados | `36` |
| Outliers aceptados | `8` |
| Fracción de inliers | `0.818181818` |
| RMSE geométrico | `0.004220624 m` |
| Candidato falso | `x8` |
| Similitud falsa | `0.993844783` |
| Inliers falsos | `3` |
| Peso robusto falso | `0.064204211` |
| Estados | `100` |
| Iteraciones | `6` |
| Convergencia | `sí` |
| Coste inicial | `142.091399456591` |
| Coste final | `0.338214553252` |
| RMSE inicial | `0.403562868 m` |
| RMSE final | `0.096010590 m` |
| Cierre inicial | `0.580529676 m` |
| Cierre final | `0.000419975 m` |
| RMSE angular inicial | `4.510797919°` |
| RMSE angular final | `0.297890121°` |
| Peso inicial del loop | `0.883769053` |
| Peso final del loop | `1.000000000` |
| Rango sin prior | `72` |
| Nulidad sin prior | `3` |
| Rango con prior | `75` |
| Nulidad con prior | `0` |
| Forma de J | `(78, 75)` |
| Forma de H | `(75, 75)` |

```text
reducción del coste:
99.761974 %

reducción del RMSE:
76.209261 %

reducción del error de cierre:
99.927657 %
```

La conclusión es:

```text
el reconocimiento visual propone candidatos

la geometría rechaza el alias perceptual

el cierre verificado crea una nueva arista

el kernel robusto protege frente a residuos extremos

la optimización redistribuye la deriva
por todo el pose graph
```

---

### 6.3.46. Resultado visual

![Loop closure: detección, verificación y corrección de la trayectoria](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/03_loop_closure.png)

La figura final resume las tres fases principales.

#### Panel izquierdo: trayectoria con deriva

Muestra:

- trayectoria real cerrada;
- trayectoria odométrica;
- veinticinco poses;
- prior sobre `x0`;
- restricciones consecutivas;
- separación entre la pose final y el origen.

El robot ha regresado físicamente al inicio, pero la odometría termina con:


```text
error de cierre:
0.580530 m

RMSE:
0.403563 m
```

#### Panel central: detección y verificación

Se comparan:

```text
x0:
candidato verdadero

x8:
alias perceptual
```

Ambos presentan una similitud visual alta.

La geometría los diferencia:


```text
x0:
36 inliers
RMSE 0.004221 m
aceptado

x8:
3 inliers
rechazado
```

La arista de cierre se crea únicamente para:

$$
x_{24}
\longleftrightarrow
x_0
$$

#### Panel derecho: trayectoria corregida

Muestra:

- trayectoria inicial atenuada;
- trayectoria optimizada;
- prior;
- arista de loop closure;
- poses corregidas;
- cierre prácticamente satisfecho.

Después de optimizar:


```text
coste:
0.338215

RMSE:
0.096011 m

error de cierre:
0.000420 m
```

La imagen deja claro que la corrección no afecta únicamente a `x24`.

Las poses intermedias se desplazan gradualmente para conservar la coherencia de las odometrías y satisfacer el cierre.

El mensaje visual principal es:

```text
parecido visual
→ candidato

geometría coherente
→ cierre aceptado

nueva arista
→ optimización global
```

---

### 6.3.47. Vídeo o demostración visual

[03_loop_closure.webm](https://github.com/user-attachments/assets/2df02f58-a50d-47cd-a19e-c2c7d27bf244)

El vídeo muestra el proceso completo desde la construcción de la trayectoria hasta la corrección final.

Primero aparece la trayectoria real cerrada.

Después se integran las veinticuatro mediciones de odometría.

La estimación crece pose a pose:

```text
x0
→ x1
→ x2
→ ...
→ x24
```

Durante esta fase se observa la acumulación progresiva de deriva.

Al terminar:

```text
el robot real vuelve al inicio

la odometría no cierra
```

A continuación se presenta la base de lugares anteriores.

La observación actual se compara con los descriptores almacenados.

Aparecen varios candidatos con su:

```text
similitud

separación temporal

identificador
```

El vídeo destaca primero `x8`.

Su similitud es alta:


$$
s(d_{24},d_8)
=
0.993844783
$$

Sin embargo, las correspondencias no admiten una transformación rígida coherente.

Solo aparecen:


```text
3 inliers
```

Por ello, el candidato se rechaza y no se añade ninguna arista.

Después se analiza `x0`.

La similitud es:


$$
s(d_{24},d_0)
=
1.000000000
$$

RANSAC encuentra:


```text
inliers:
36

outliers:
8

fracción de inliers:
0.818182

RMSE geométrico:
0.004221 m
```

El candidato supera:

```text
similitud

separación temporal

verificación geométrica
```

Entonces se incorpora:

$$
\text{loop}_{24,0}
$$

La nueva arista revela la inconsistencia global de la trayectoria.

Comienza la optimización robusta.

En cada iteración se muestran:

```text
coste

RMSE

error de cierre

damping

norma del incremento

peso robusto del loop

aceptación del paso
```

La evolución es:

| Iteración | Coste | RMSE | Cierre | Peso del loop |
|---:|---:|---:|---:|---:|
| `0` | `142.091399457` | `0.403562868 m` | `0.580529676 m` | `0.883769053` |
| `1` | `2.429965631` | `0.158127494 m` | `0.080531020 m` | `1.000000000` |
| `2` | `0.342110460` | `0.099652113 m` | `0.000821290 m` | `1.000000000` |
| `3` | `0.338233873` | `0.096142342 m` | `0.000436168 m` | `1.000000000` |
| `4` | `0.338214564` | `0.096012954 m` | `0.000420330 m` | `1.000000000` |
| `5` | `0.338214553` | `0.096010603 m` | `0.000419977 m` | `1.000000000` |
| `6` | `0.338214553` | `0.096010590 m` | `0.000419975 m` | `1.000000000` |

Los estados interpolados permiten observar que todas las poses se desplazan gradualmente.

La primera iteración elimina la mayor parte de la deriva.

Las restantes refinan el equilibrio entre:

```text
prior

odometría

loop closure
```

Después se explica la robustez.

El falso candidato tendría un peso pequeño:


$$
w_{\mathrm{falso}}
=
0.064204211
$$

Esto no sustituye la verificación geométrica, pero limita el daño de un factor extremo que llegara al optimizador.

El vídeo termina comparando:


```text
coste:
142.091399
→
0.338215

RMSE:
0.403563 m
→
0.096011 m

error de cierre:
0.580530 m
→
0.000420 m
```

El mensaje final es:

```text
el reconocimiento propone

la geometría verifica

el loop closure añade redundancia

la robustez limita outliers

la optimización redistribuye la deriva
```

---

### 6.3.48. Resumen rápido

- Un loop closure conecta dos poses alejadas temporalmente.
- Ambas poses corresponden a un lugar revisitado.
- El cierre físico y el cierre detectado no son lo mismo.
- La odometría acumula deriva.
- La trayectoria puede no cerrar aunque el robot regrese.
- El reconocimiento de lugares genera candidatos.
- Una base de datos almacena keyframes anteriores.
- Los descriptores globales permiten recuperar lugares.
- Los descriptores locales permiten verificar geometría.
- ORB es útil para características visuales binarias.
- Un vocabulario visual resume observaciones.
- La similitud visual no prueba una transformación correcta.
- La asociación de datos establece correspondencias.
- El aliasing perceptual produce lugares ambiguos.
- Un falso positivo introduce una restricción incorrecta.
- Un falso negativo pierde una oportunidad de corrección.
- La consistencia temporal reduce detecciones accidentales.
- La covisibilidad puede reforzar candidatos.
- RANSAC separa inliers y outliers.
- PnP estima una pose a partir de correspondencias 3D-2D.
- La matriz esencial relaciona vistas calibradas.
- ICP puede verificar cierres LiDAR.
- El cierre produce una transformación relativa.
- La medición tiene incertidumbre.
- La información es la inversa de la covarianza.
- El factor depende de dos poses.
- El residuo compara medición y predicción.
- Añadir la arista crea un ciclo.
- El ciclo introduce redundancia.
- La inconsistencia revela deriva.
- La optimización redistribuye el error.
- No se corrige únicamente la última pose.
- Las odometrías limitan cambios bruscos.
- Varios cierres pueden reforzar el mapa.
- Los cierres deben ser mutuamente compatibles.
- Un coste cuadrático es sensible a outliers.
- Los kernels robustos reducen su influencia.
- Huber conserva comportamiento cuadrático cerca de cero.
- Switchable constraints pueden desactivar cierres.
- DCS reduce dinámicamente la información.
- El front-end detecta y verifica.
- El back-end optimiza.
- Los keyframes reducen el número de comparaciones.
- Un cierre puede ejecutarse online.
- El ground truth se utiliza para evaluar.
- La separación temporal mínima evita cierres triviales.
- La transformación debe respetar el sentido de la arista.
- La covarianza debe reflejar la calidad geométrica.
- ORB-SLAM3 es una conexión con reconocimiento y cierre visual.
- Loop closure es una pieza central de Graph SLAM.

---

### 6.3.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Introduce la deriva de odometría |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Explica cómo se optimizan las poses |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta el loop como un factor |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define el residuo de la nueva arista |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Integra el cierre en el objetivo global |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Define el peso del cierre |
| [5.5. Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | Fija el sistema de referencia |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Redistribuye la inconsistencia |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Muestra los bloques creados por la arista |
| ORB-SLAM3 | Conexión con reconocimiento visual, keyframes y cierres |
| Reconocimiento de lugares | Recupera candidatos anteriores |
| Asociación de datos | Establece correspondencias |
| Verificación geométrica | Decide si el candidato es válido |
| RANSAC | Rechaza correspondencias incompatibles |
| Bag of Visual Words | Recupera imágenes similares |
| Covisibilidad | Refuerza la consistencia local |
| PnP | Estima pose mediante puntos 3D-2D |
| Matriz esencial | Estima geometría entre dos vistas |
| ICP | Alinea nubes de puntos |
| Kernels robustos | Limitan el efecto de cierres falsos |
| Switchable constraints | Permiten desactivar restricciones |
| Dynamic Covariance Scaling | Reduce dinámicamente el peso de outliers |
| Front-end | Detecta y verifica el loop |
| Back-end | Optimiza el grafo con la nueva arista |

---

### 6.3.50. Siguiente lectura recomendada

Después de comprender el cierre de bucle, la continuidad natural es:

```text
observación actual
→ reconocimiento de lugar

candidato
→ verificación geométrica

transformación relativa
→ arista de loop closure

nueva arista
→ optimización global

optimización
→ trayectoria corregida
```

Las siguientes lecturas recomendadas son:

1. **Asociación de datos en SLAM**  
   Para comprender cómo se relacionan observaciones actuales y anteriores.

2. **Reconocimiento de lugares visual**  
   Para estudiar vocabularios visuales, descriptores y recuperación de keyframes.

3. **Verificación geométrica**  
   Para estudiar RANSAC, PnP, matriz esencial e ICP.

4. **Funciones robustas**  
   Para limitar el efecto de cierres incorrectos.

5. **Switchable constraints y DCS**  
   Para tratar outliers dentro de la optimización.

6. **Relocalización**  
   Para recuperar la pose cuando se pierde el seguimiento.

7. **SLAM visual con ORB-SLAM3**  
   Para conectar keyframes, mapa, reconocimiento y optimización.

> **Idea de continuidad:**  
> El loop closure transforma una revisita en una restricción global. El reconocimiento de lugares propone la correspondencia, la verificación geométrica estima y valida la transformación, y la optimización utiliza la nueva arista para redistribuir la deriva acumulada por toda la trayectoria.

---

<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

Un *landmark* es una referencia del entorno que puede observarse desde una o varias poses del robot.

Puede representar:

- una esquina visual;
- un punto característico;
- una baliza;
- una señal;
- una etiqueta AprilTag;
- un reflector LiDAR;
- un árbol;
- una puerta;
- una farola;
- un objeto semántico;
- cualquier elemento suficientemente estable y reconocible.

En un grafo de SLAM, los landmarks pueden aparecer de dos formas principales:

```text
landmark conocido:
su posición ya está fijada

landmark desconocido:
su posición es una variable que debe estimarse
```

Cuando el landmark es conocido, actúa como una referencia absoluta o semiglobal.

Cuando es desconocido, el robot y el landmark se estiman conjuntamente.

```text
pose del robot
      │
      │ observación
      ▼
   landmark
```

Una observación crea una arista entre la pose desde la que se detectó el landmark y la posición del landmark.

$$
x_i
\longleftrightarrow
l_j
$$

El objetivo del SLAM con landmarks es encontrar las poses y, cuando sea necesario, las posiciones de los landmarks que mejor explican todas las observaciones:

$$
X^*,L^*
=
\arg\min_{X,L}
\left[
F_{\mathrm{prior}}
+
F_{\mathrm{odom}}
+
F_{\mathrm{landmarks}}
\right]
$$

donde:

$$
X=
\left\{
x_0,x_1,\ldots,x_N
\right\}
$$

y:

$$
L=
\left\{
l_0,l_1,\ldots,l_M
\right\}
$$

```mermaid
flowchart LR
    O["Odometría"]
    P["Poses del robot"]
    S["Sensor"]
    D["Detección"]
    A["Asociación de datos"]
    L["Landmarks"]
    F["Factores pose-landmark"]
    G["Grafo de SLAM"]
    R["Trayectoria y mapa"]

    O --> P
    P --> S
    S --> D
    D --> A
    A --> L
    P --> F
    L --> F
    F --> G
    G --> R

    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam"
    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle"
    click G "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
```

La idea central es:

```text
las poses explican dónde estaba el robot

los landmarks explican qué referencias había en el entorno

las observaciones relacionan ambas cosas

la optimización ajusta trayectoria y mapa conjuntamente
```

---

### 6.4.1. Idea central

Un landmark es un elemento del entorno que puede volver a observarse.

Su utilidad no depende solo de que sea visible.

También debe ser:

- suficientemente estable;
- distinguible;
- localizable;
- asociable entre observaciones;
- útil para restringir la pose.

Un landmark puede ayudar a corregir la trayectoria porque una misma referencia observada desde varias poses introduce redundancia.

---

### 6.4.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. definir qué es un landmark;
2. distinguir landmark físico y representación matemática;
3. distinguir landmark conocido y desconocido;
4. interpretar un landmark como referencia absoluta;
5. interpretar un landmark como variable;
6. reconocer una arista pose-landmark;
7. construir un grafo bipartito de poses y landmarks;
8. representar landmarks en 2D;
9. representar landmarks en 3D;
10. explicar una observación cartesiana relativa;
11. explicar una observación de rango;
12. explicar una observación de rumbo;
13. explicar una observación rango-rumbo;
14. explicar una observación de píxel;
15. interpretar una función de medición;
16. construir una predicción de observación;
17. definir un residuo pose-landmark;
18. interpretar la covarianza de observación;
19. interpretar la matriz de información;
20. comprender la triangulación;
21. comprender la inicialización de landmarks;
22. comprender la asociación de datos;
23. distinguir correspondencia correcta e incorrecta;
24. reconocer un landmark observado varias veces;
25. comprender la reducción de incertidumbre;
26. interpretar un landmark conocido como prior;
27. interpretar un landmark desconocido como variable;
28. explicar el anclaje mediante referencias conocidas;
29. comprender la libertad de gauge;
30. entender la estructura del jacobiano;
31. reconocer bloques pose-landmark;
32. comprender la estructura dispersa;
33. interpretar la eliminación de landmarks;
34. relacionar el problema con Schur complement;
35. reconocer landmarks visuales;
36. reconocer AprilTags;
37. relacionar OpenCV con detección y pose;
38. reconocer landmarks LiDAR;
39. reconocer landmarks semánticos;
40. comprender mapas semánticos;
41. reconocer landmarks dinámicos;
42. comprender kernels robustos;
43. distinguir front-end y back-end;
44. reconocer errores comunes;
45. preparar la implementación del ejemplo;
46. interpretar una figura pose-landmark;
47. planificar una animación didáctica;
48. conectar landmarks con Graph SLAM;
49. conectar landmarks con asociación de datos;
50. conectar landmarks con aplicaciones reales.

---

### 6.4.3. Qué es un landmark

Un landmark es una entidad del entorno que puede utilizarse como referencia geométrica.

Matemáticamente puede representarse como:

$$
l_j
$$

En 2D, un landmark puntual puede ser:

$$
l_j=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}
\end{bmatrix}
$$

En 3D:

$$
l_j=
\begin{bmatrix}
l_{x_j}\\
l_{y_j}\\
l_{z_j}
\end{bmatrix}
$$

El landmark no tiene por qué coincidir con un objeto completo.

Puede ser simplemente un punto estable de una superficie.

---

### 6.4.4. Landmark físico y landmark matemático

Un mismo objeto físico puede originar varios landmarks matemáticos.

Ejemplo:

```text
objeto físico:
una ventana

landmarks posibles:
cuatro esquinas
centro
bordes
descriptor semántico
```

También puede ocurrir lo contrario.

Un landmark matemático puede representar una entidad abstracta:

```text
centro de una puerta

eje de una señal

centro de una etiqueta

posición de un árbol
```

---

### 6.4.5. Landmark conocido

Un landmark conocido tiene una posición previamente disponible:

$$
l_j=l_j^{\mathrm{conocido}}
$$

Puede proceder de:

- un mapa previo;
- una calibración;
- topografía;
- GNSS;
- balizas;
- infraestructura instrumentada;
- etiquetas instaladas;
- planos del edificio.

En ese caso, el landmark no necesita optimizarse.

La observación restringe directamente la pose del robot.

---

### 6.4.6. Landmark desconocido

Un landmark desconocido no tiene una posición global inicial fiable.

Se añade como variable:

$$
l_j\in\mathbb{R}^d
$$

La optimización estima simultáneamente:

$$
X
$$

y:

$$
L
$$

Por tanto, el estado completo puede ser:

$$
Y=
\begin{bmatrix}
x_0\\
x_1\\
\vdots\\
x_N\\
l_0\\
l_1\\
\vdots\\
l_M
\end{bmatrix}
$$

---

### 6.4.7. Landmark parcialmente conocido

Algunas referencias no son completamente conocidas.

Ejemplos:

- se conoce una línea, pero no el punto exacto;
- se conoce la altura, pero no la posición horizontal;
- se conoce la identidad, pero no la pose;
- se conoce una región aproximada;
- existe un prior con incertidumbre.

En ese caso se añade un prior débil:

$$
l_j
\approx
\bar l_j
$$

con covarianza:

$$
\Sigma_{l_j}
$$

---

### 6.4.8. Poses y landmarks como nodos

En un grafo de factores aparecen dos tipos de variables:

```text
poses:
x0, x1, ..., xN

landmarks:
l0, l1, ..., lM
```

Una estructura sencilla es:

```text
x0 ─ x1 ─ x2 ─ x3
│    │ ╲  │    │
l0   l1   l2   l3
```

Las aristas horizontales pueden representar odometría.

Las aristas pose-landmark representan observaciones.

---

### 6.4.9. Grafo bipartito de observaciones

Si se ignoran temporalmente las aristas pose-pose, la parte de observaciones forma un grafo bipartito.

Un conjunto contiene poses.

El otro contiene landmarks.

Las aristas solo conectan elementos de conjuntos diferentes:

$$
x_i
\longleftrightarrow
l_j
$$

Esta estructura permite identificar qué poses observan cada landmark.

---

### 6.4.10. Observación de un landmark

Una observación se representa mediante:

$$
z_{ij}
$$

donde:

- $i$ identifica la pose;
- $j$ identifica el landmark.

La medición depende del sensor.

Puede contener:

- posición relativa;
- distancia;
- ángulo;
- rango y rumbo;
- coordenadas de píxel;
- descriptor;
- profundidad;
- orientación relativa;
- clase semántica.

---

### 6.4.11. Función de medición

La predicción de una observación se escribe como:

$$
\hat z_{ij}
=
h(x_i,l_j)
$$

La función:

$$
h
$$

modela cómo debería observarse el landmark desde la pose actual.

El residuo es:

$$
e_{ij}
=
z_{ij}
-
h(x_i,l_j)
$$

Cuando la medición pertenece a una geometría no euclídea, el residuo debe construirse con la operación adecuada.

---

### 6.4.12. Observación cartesiana relativa

En 2D, la posición del landmark en el sistema del robot puede expresarse como:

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

donde:

$$
p_i=
\begin{bmatrix}
p_{x_i}\\
p_{y_i}
\end{bmatrix}
$$

---

### 6.4.13. Derivación de la predicción cartesiana

La diferencia global es:

$$
d_{ij}
=
l_j-p_i
$$

Para expresarla en el marco local del robot:

$$
\hat z_{ij}
=
R_i^T d_{ij}
$$

con:

$$
R_i=
\begin{bmatrix}
\cos\theta_i&-\sin\theta_i\\
\sin\theta_i&\cos\theta_i
\end{bmatrix}
$$

La traspuesta transforma del marco global al marco local.

---

### 6.4.14. Observación de rango

Un sensor puede medir únicamente la distancia:

$$
z_{ij}^{r}
=
r_{ij}
$$

La predicción es:

$$
\hat r_{ij}
=
\left\|
l_j-p_i
\right\|_2
$$

El residuo es:

$$
e_{ij}^{r}
=
z_{ij}^{r}
-
\hat r_{ij}
$$

Una sola observación de rango restringe al landmark a una circunferencia en 2D.

---

### 6.4.15. Observación de rumbo

Una observación angular mide la dirección del landmark respecto al robot:

$$
z_{ij}^{\beta}
=
\beta_{ij}
$$

La predicción es:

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

El error angular debe normalizarse.

---

### 6.4.16. Observación rango-rumbo

En 2D es habitual utilizar:

$$
z_{ij}
=
\begin{bmatrix}
r_{ij}\\
\beta_{ij}
\end{bmatrix}
$$

La predicción es:

$$
h(x_i,l_j)
=
\begin{bmatrix}
\sqrt{\Delta x^2+\Delta y^2}\\
\operatorname{wrap}
\left[
\operatorname{atan2}(\Delta y,\Delta x)-\theta_i
\right]
\end{bmatrix}
$$

con:

$$
\Delta x=l_{x_j}-p_{x_i}
$$

$$
\Delta y=l_{y_j}-p_{y_i}
$$

---

### 6.4.17. Observación mediante cámara

Una cámara no suele medir directamente la posición 3D completa.

Puede observar coordenadas de píxel:

$$
z_{ij}^{\mathrm{img}}
=
\begin{bmatrix}
u_{ij}\\
v_{ij}
\end{bmatrix}
$$

La predicción se obtiene proyectando el landmark:

$$
\hat z_{ij}^{\mathrm{img}}
=
\pi
\left(
T_{CW_i}l_j
\right)
$$

donde:

$$
\pi
$$

es el modelo de proyección de la cámara.

---

### 6.4.18. Modelo de cámara pinhole

Para un punto en coordenadas de cámara:

$$
P_C=
\begin{bmatrix}
X_C\\
Y_C\\
Z_C
\end{bmatrix}
$$

la proyección ideal es:

$$
u
=
f_x\frac{X_C}{Z_C}+c_x
$$

$$
v
=
f_y\frac{Y_C}{Z_C}+c_y
$$

El residuo visual es la diferencia de reproyección.

---

### 6.4.19. Error de reproyección

Para una observación de píxel:

$$
z_{ij}
$$

y su predicción:

$$
\hat z_{ij}
$$

el residuo es:

$$
e_{ij}^{\mathrm{repr}}
=
z_{ij}-\hat z_{ij}
$$

El coste puede ser:

$$
F_{ij}
=
e_{ij}^{T}
\Omega_{ij}
e_{ij}
$$

Este error es central en *bundle adjustment*.

---

### 6.4.20. Landmark con orientación

Algunos landmarks tienen orientación propia.

Una etiqueta AprilTag puede representarse mediante una pose:

$$
l_j\in SE(3)
$$

En 2D, una baliza orientada podría ser:

$$
l_j=
\begin{bmatrix}
l_x\\
l_y\\
l_\theta
\end{bmatrix}
$$

La observación sería entonces una transformación relativa entre dos poses.

---

### 6.4.21. AprilTags como landmarks

Una etiqueta AprilTag contiene una identidad codificada.

Esto facilita:

- detección;
- identificación;
- asociación de datos;
- estimación de pose;
- reutilización de observaciones.

Si la pose global de la etiqueta es conocida, actúa como referencia.

Si no se conoce, puede añadirse como variable del mapa.

---

### 6.4.22. Landmark visual puntual

Un landmark visual puntual suele estar asociado a:

```text
posición 3D

descriptor

keyframes que lo observan

nivel de escala

ángulo de visión

calidad

estado válido o inválido
```

La posición se estima a partir de varias observaciones.

El descriptor ayuda a reconocer el mismo punto en nuevas imágenes.

---

### 6.4.23. Detección de características

Un detector localiza regiones distintivas de una imagen.

Ejemplos conceptuales:

- esquinas;
- blobs;
- contornos;
- puntos de alta variación;
- regiones repetibles.

El detector decide dónde observar.

El descriptor intenta identificar qué se ha observado.

---

### 6.4.24. Descriptores de características

Cada landmark visual puede asociarse a un descriptor:

$$
d_j
$$

Una observación actual tiene descriptor:

$$
d_{ij}
$$

La asociación puede basarse en una distancia:

$$
D(d_{ij},d_j)
$$

Para descriptores binarios se utiliza habitualmente distancia de Hamming.

---

### 6.4.25. Asociación de datos

La asociación de datos responde:

```text
¿esta observación corresponde
a qué landmark del mapa?
```

Formalmente:

$$
z_{i,k}
\longrightarrow
l_j
$$

Una asociación correcta añade una restricción útil.

Una asociación incorrecta introduce un outlier.

---

### 6.4.26. Landmark nuevo o ya existente

Ante una observación, el sistema debe decidir:

```text
caso A:
corresponde a un landmark conocido

caso B:
crea un landmark nuevo

caso C:
la observación es ambigua

caso D:
la observación se rechaza
```

Esta decisión pertenece principalmente al front-end.

---

### 6.4.27. Triangulación

Un landmark visual 3D puede estimarse a partir de varias observaciones.

Dos rayos ideales deberían intersectar en el punto:

$$
l_j
$$

Con ruido, no se cruzan exactamente.

La triangulación busca una posición compatible con ambas observaciones.

Una línea base pequeña produce alta incertidumbre en profundidad.

---

### 6.4.28. Inicialización de un landmark

La inicialización depende del sensor.

#### Rango-rumbo

Una medición puede transformarse directamente al marco global:

$$
l_j^{(0)}
=
p_i
+
R_i
\begin{bmatrix}
r\cos\beta\\
r\sin\beta
\end{bmatrix}
$$

#### Cámara monocular

Una sola observación no determina la profundidad.

Se necesita:

- otra vista;
- un prior;
- un sensor de profundidad;
- una parametrización inversa.

---

### 6.4.29. Profundidad inversa

Para landmarks visuales lejanos puede utilizarse profundidad inversa:

$$
\rho
=
\frac{1}{d}
$$

Esta parametrización puede ser más estable cuando la profundidad es grande o inicialmente incierta.

El landmark puede describirse mediante:

```text
pose de anclaje

dirección del rayo

profundidad inversa
```

---

### 6.4.30. Landmark observado una vez

Un landmark observado una sola vez aporta poca información.

Puede quedar:

- mal localizado;
- ambiguo;
- condicionado por la pose;
- sensible al ruido;
- no observable en profundidad.

Muchos sistemas exigen varias observaciones antes de considerarlo estable.

---

### 6.4.31. Landmark observado varias veces

Cuando varias poses observan el mismo landmark:

```text
x1 ─ l0

x2 ─ l0

x3 ─ l0
```

se crea redundancia.

El landmark relaciona poses temporalmente diferentes.

Esta estructura puede ayudar a corregir deriva incluso sin una arista pose-pose directa.

---

### 6.4.32. Landmark como cierre indirecto

Supongamos que:

$$
x_i
$$

y:

$$
x_j
$$

observan el mismo landmark:

$$
l_k
$$

Entonces existe el camino:

```text
xi → lk → xj
```

La asociación compartida introduce una relación indirecta entre ambas poses.

Por ello, reconocer landmarks antiguos puede tener un efecto parecido a un cierre de ciclo.

---

### 6.4.33. Landmark conocido como referencia absoluta

Si:

$$
l_j
$$

es conocido globalmente, una observación aporta información absoluta sobre la pose.

Ejemplo:

```text
AprilTag calibrado en una pared

baliza de posición conocida

hito topográfico

señal cartografiada
```

La pose debe situarse de modo que la predicción coincida con la observación.

---

### 6.4.34. Landmark conocido y prior de pose

Un landmark conocido no es exactamente lo mismo que un prior directo sobre la pose.

El prior impone:

$$
x_i\approx\bar x_i
$$

La observación de landmark impone:

$$
h(x_i,l_j^{\mathrm{conocido}})
\approx
z_{ij}
$$

La restricción depende de la geometría y de lo que mida el sensor.

---

### 6.4.35. Landmark desconocido y gauge

Si todas las poses y landmarks son desconocidos y solo existen mediciones relativas, el sistema conserva libertad global.

En 2D puede trasladarse y rotarse todo el conjunto sin cambiar las observaciones.

Por ello se necesita:

- un prior de pose;
- un landmark conocido;
- una referencia externa;
- una convención de anclaje.

---

### 6.4.36. Residuo pose-landmark

Para una observación cartesiana relativa:

$$
e_{ij}
=
z_{ij}
-
R_i^T
\left(
l_j-p_i
\right)
$$

El factor depende de:

```text
pose xi

landmark lj
```

Por tanto, produce dos bloques de jacobiano.

---

### 6.4.37. Jacobiano respecto a la pose

Para:

$$
\hat z_{ij}
=
R_i^T(l_j-p_i)
$$

el jacobiano respecto a la posición de la pose contiene:

$$
-R_i^T
$$

La derivada respecto al ángulo depende de la posición relativa del landmark.

Cuanto más lejos esté el landmark, mayor puede ser el efecto de un pequeño error angular.

---

### 6.4.38. Jacobiano respecto al landmark

Para la misma observación:

$$
\frac{\partial\hat z_{ij}}
{\partial l_j}
=
R_i^T
$$

El factor añade un bloque en las columnas de la pose y otro en las del landmark.

La fila global tiene el patrón:

$$
J_{ij}
=
\begin{bmatrix}
0&\cdots&A_{ij}&\cdots&B_{ij}&\cdots&0
\end{bmatrix}
$$

---

### 6.4.39. Estructura dispersa

Cada observación depende de pocas variables.

Un factor pose-landmark solo afecta a:

```text
una pose

un landmark
```

Por ello, el jacobiano global contiene muchos bloques nulos.

La Hessiana refleja:

- conexiones pose-pose;
- conexiones pose-landmark;
- landmarks compartidos;
- priors.

---

### 6.4.40. Eliminación de landmarks

En problemas visuales puede haber muchas más variables de landmarks que poses.

Una estrategia habitual consiste en eliminar temporalmente los incrementos de landmarks del sistema lineal.

Si el sistema se divide como:

$$
\begin{bmatrix}
H_{pp}&H_{pl}\\
H_{lp}&H_{ll}
\end{bmatrix}
\begin{bmatrix}
\Delta p\\
\Delta l
\end{bmatrix}
=
-
\begin{bmatrix}
g_p\\
g_l
\end{bmatrix}
$$

se puede formar un sistema reducido sobre poses.

---

### 6.4.41. Complemento de Schur

El sistema reducido es:

$$
\left(
H_{pp}
-
H_{pl}H_{ll}^{-1}H_{lp}
\right)
\Delta p
=
-
g_p
+
H_{pl}H_{ll}^{-1}g_l
$$

Después se recuperan los incrementos de landmarks.

Esta técnica es fundamental en muchos problemas de *bundle adjustment*.

---

### 6.4.42. Landmarks semánticos

Un landmark semántico representa una entidad con significado:

- puerta;
- silla;
- coche;
- poste;
- árbol;
- señal;
- edificio;
- habitación.

Puede incluir:

```text
clase

posición

orientación

tamaño

identidad

confianza

estado dinámico
```

Esto permite construir mapas más interpretables.

---

### 6.4.43. Mapas semánticos

Un mapa semántico combina geometría y significado.

Puede responder:

```text
dónde está una puerta

qué objetos hay en una habitación

qué elementos son transitables

qué referencias son permanentes

qué objetos pueden moverse
```

Los factores pueden relacionar poses con objetos completos, planos o regiones.

---

### 6.4.44. Errores comunes

#### Confundir detección con asociación

Detectar una esquina no indica automáticamente qué landmark es.

#### Crear un landmark por cada observación

Se duplican referencias que deberían representar el mismo elemento.

#### Asociar observaciones diferentes al mismo landmark

Se introduce una restricción falsa.

#### No comprobar visibilidad

Un landmark detrás del sensor no debería producir una observación válida.

#### Ignorar el campo de visión

La geometría debe respetar el sensor.

#### No modelar el alcance máximo

Los landmarks demasiado lejanos pueden no ser observables.

#### Tratar una medición angular como euclídea

Los ángulos deben normalizarse.

#### Utilizar una covarianza arbitraria

La confianza debe reflejar el sensor y la geometría.

#### Inicializar mal la profundidad

Una cámara monocular no determina profundidad con una sola vista.

#### Triangular con línea base pequeña

La estimación puede ser muy incierta.

#### No distinguir landmark conocido y variable

La estructura del estado cambia.

#### Optimizar una referencia que debería estar fija

Se pierde el marco global esperado.

#### Fijar como exacto un landmark incierto

Puede deformarse la trayectoria.

#### No anclar el sistema

Aparece libertad de gauge.

#### No eliminar landmarks inestables

Las referencias dinámicas o poco observadas degradan el mapa.

#### Utilizar objetos móviles como referencias estáticas

El modelo deja de ser válido.

#### No aplicar funciones robustas

Una asociación incorrecta puede influir demasiado.

#### No comprobar jacobianos

Un error de signo puede impedir la convergencia.

#### Mezclar marcos de referencia

La medición y la predicción deben expresarse en el mismo marco.

#### No conservar identificadores

La asociación temporal requiere identidades consistentes.

---

### 6.4.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `04_landmarks_slam.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/06_graph_slam/04_landmarks_slam.py)

El script construye un ejemplo determinista de SLAM 2D con poses y landmarks.

```text
14 poses del robot

6 landmarks

2 landmarks conocidos y fijos

4 landmarks desconocidos y optimizables

13 restricciones de odometría

46 observaciones pose-landmark

1 prior sobre x0
```

La estructura conceptual es:

```text
x0 ─ x1 ─ x2 ─ ... ─ x13
│ ╲   │  ╲       ╲   │
l0  l2  l3  ...   l4  l5
```

Los nodos se dividen en:

```text
poses:
x0, x1, ..., x13

landmarks conocidos:
l0, l1

landmarks desconocidos:
l2, l3, l4, l5
```

Los landmarks conocidos no forman parte del vector de variables porque permanecen fijos.

Los landmarks desconocidos sí se estiman conjuntamente con las poses.

La dimensión del estado es:

$$
14\cdot3+4\cdot2=50
$$

El programa calcula:

```text
trayectoria real

odometría con deriva

campo de visión y alcance

observaciones cartesianas locales

inicialización de landmarks desconocidos

grafo pose-landmark

residuos de prior, odometría y observaciones

jacobianos locales

jacobiano global J

matriz de información efectiva

Hessiana H

gradiente g

kernel robusto de Huber

complemento de Schur

rango y libertad de gauge

optimización con Levenberg-Marquardt

métricas antes y después
```

Los parámetros del experimento son:

```python
LANDMARKS_DESCONOCIDOS = ("l2", "l3", "l4", "l5")
CAMPO_VISION_GRADOS = 250.0
ALCANCE_MINIMO = 0.35
ALCANCE_MAXIMO = 5.8

EPSILON_JACOBIANO = 1e-7
MAX_ITERACIONES = 40
TOLERANCIA_INCREMENTO = 1e-9
TOLERANCIA_COSTE_RELATIVO = 1e-11
LAMBDA_INICIAL = 1e-3
DELTA_HUBER_OBSERVACION = 6.0

SIGMAS_PRIOR_POSE = np.array(
    [0.020, 0.020, np.deg2rad(0.45)], dtype=float
)
SIGMAS_ODOMETRIA = np.array(
    [0.085, 0.075, np.deg2rad(1.8)], dtype=float
)
SIGMAS_OBSERVACION = np.array([0.075, 0.075], dtype=float)

SESGO_ESCALA = 1.012
SESGO_LATERAL = 0.008
SESGO_ANGULAR_GRADOS = 0.24


```

No se emplean números aleatorios. La trayectoria, los errores de odometría, las observaciones y las iteraciones son reproducibles.

---

#### Modelo matemático de observación

La posición de un landmark en el sistema local de la pose es:

$$
\hat z_{ij}
=
R(\theta_i)^T
\left(
l_j-p_i
\right)
$$

La medición utilizada por el factor es:

$$
z_{ij}
=
\hat z_{ij}
+
n_{ij}
$$

El residuo cartesiano es:

$$
e_{ij}
=
\hat z_{ij}
-
z_{ij}
$$

Cada factor de observación depende de:

```text
una pose xi

un landmark lj
```

Cuando el landmark es conocido, solo la pose aporta columnas al jacobiano.

Cuando el landmark es desconocido, el factor aporta un bloque de pose y otro de landmark.

---

### 6.4.45.1. Validación y geometría básica

Estas funciones fijan las convenciones geométricas utilizadas en todo el ejemplo.

Las poses pertenecen a:

$$
SE(2)
$$

Los landmarks son puntos euclídeos:

$$
l_j\in\mathbb{R}^2
$$

#### Normalizar angulo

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

#### Validar landmarks

Valida un diccionario nombre -> posición 2D.

```python
def validar_landmarks(landmarks, nombre="landmarks"):
    """Valida un diccionario nombre -> posición 2D."""

    if not isinstance(landmarks, dict) or not landmarks:
        raise ValueError(f"{nombre} debe ser un diccionario no vacío.")
    return {
        str(clave): validar_landmark(valor, f"{nombre}[{clave!r}]")
        for clave, valor in landmarks.items()
    }
```

#### Conversión de pose a matriz de SE(2)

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

#### Conversión de matriz de SE(2) a pose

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

#### Composición de poses en SE(2)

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

#### Movimiento relativo entre poses

Calcula pose_origen⁻¹ ⊕ pose_destino.

```python
def calcular_movimiento_relativo(pose_origen, pose_destino):
    """Calcula pose_origen⁻¹ ⊕ pose_destino."""

    return componer_poses_se2(
        invertir_pose_se2(pose_origen),
        pose_destino,
    )
```

#### Aplicar incremento pose

Aplica una perturbación local por la derecha a una pose.

```python
def aplicar_incremento_pose(pose, incremento):
    """Aplica una perturbación local por la derecha a una pose."""

    return componer_poses_se2(
        validar_pose(pose),
        validar_pose(incremento, "incremento de pose"),
    )
```

#### Aplicar incremento landmark

Aplica un incremento euclídeo a un landmark 2D.

```python
def aplicar_incremento_landmark(landmark, incremento):
    """Aplica un incremento euclídeo a un landmark 2D."""

    landmark = validar_landmark(landmark)
    incremento = validar_landmark(incremento, "incremento de landmark")
    return validar_landmark(landmark + incremento)
```

#### Matriz de rotación 2D

Devuelve una matriz de rotación plana.

```python
def rotacion_2d(theta):
    """Devuelve una matriz de rotación plana."""

    theta = normalizar_angulo(theta)
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s], [s, c]], dtype=float)
```

#### Crear covarianza diagonal

Crea una covarianza diagonal desde desviaciones estándar.

```python
def crear_covarianza_diagonal(sigmas):
    """Crea una covarianza diagonal desde desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)
    if sigmas.ndim != 1 or len(sigmas) == 0:
        raise ValueError("Los sigmas deben formar un vector no vacío.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Los sigmas deben ser positivos y finitos.")
    return np.diag(sigmas**2)
```

#### Calcular matriz informacion

Valida e invierte una matriz de covarianza.

```python
def calcular_matriz_informacion(covarianza):
    """Valida e invierte una matriz de covarianza."""

    covarianza = np.asarray(covarianza, dtype=float)
    if covarianza.ndim != 2 or covarianza.shape[0] != covarianza.shape[1]:
        raise ValueError("La covarianza debe ser cuadrada.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.min(np.linalg.eigvalsh(covarianza)) <= 0.0:
        raise ValueError("La covarianza debe ser definida positiva.")
    return np.linalg.inv(covarianza)
```

### 6.4.45.2. Trayectoria, odometría y landmarks

Este bloque crea el escenario, simula la deriva y genera observaciones solo cuando el landmark está dentro del alcance y del campo de visión.

La trayectoria real es abierta y suave:

$$
x(t)=-4.4+8.8t
$$

$$
y(t)=0.95\sin(2\pi t)+0.28\sin(4\pi t)
$$

El campo de visión es:

$$
250^\circ
$$

y el alcance válido es:

$$
0.35\ \text{m}
\le r
\le
5.8\ \text{m}
$$

#### Crear trayectoria real

Crea una trayectoria suave y abierta para el robot.

```python
def crear_trayectoria_real(numero_poses=NUMERO_POSES):
    """Crea una trayectoria suave y abierta para el robot."""

    numero_poses = int(numero_poses)
    if numero_poses < 10:
        raise ValueError("Se requieren al menos diez poses.")

    t = np.linspace(0.0, 1.0, numero_poses, dtype=float)
    x = -4.4 + 8.8 * t
    y = 0.95 * np.sin(2.0 * np.pi * t) + 0.28 * np.sin(4.0 * np.pi * t)

    dx = np.gradient(x)
    dy = np.gradient(y)
    theta = np.arctan2(dy, dx)

    return validar_trayectoria(
        np.column_stack((x, y, theta)),
        "trayectoria real",
    )
```

#### Crear mediciones odometria

Genera odometría determinista con deriva moderada.

```python
def crear_mediciones_odometria(trayectoria_real):
    """Genera odometría determinista con deriva moderada."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    ideales = []
    medidas = []

    for indice in range(1, len(trayectoria_real)):
        ideal = calcular_movimiento_relativo(
            trayectoria_real[indice - 1],
            trayectoria_real[indice],
        )

        escala = SESGO_ESCALA + 0.003 * np.sin(0.41 * indice)
        error_longitudinal = 0.005 * np.cos(0.33 * indice)
        error_lateral = SESGO_LATERAL + 0.004 * np.sin(0.57 * indice)
        error_angular = np.deg2rad(
            SESGO_ANGULAR_GRADOS
            + 0.09 * np.sin(0.37 * indice)
            + 0.04 * np.cos(0.23 * indice)
        )

        medida = validar_pose(
            np.array(
                [
                    ideal[0] * escala + error_longitudinal,
                    ideal[1] + error_lateral,
                    ideal[2] + error_angular,
                ],
                dtype=float,
            ),
            f"odometría {indice - 1}-{indice}",
        )
        ideales.append(ideal)
        medidas.append(medida)

    return {
        "ideal": np.asarray(ideales, dtype=float),
        "measured": np.asarray(medidas, dtype=float),
    }
```

#### Integrar odometria

Integra una secuencia de mediciones relativas.

```python
def integrar_odometria(pose_inicial, mediciones):
    """Integra una secuencia de mediciones relativas."""

    pose_inicial = validar_pose(pose_inicial, "pose inicial")
    mediciones = validar_trayectoria(mediciones, "mediciones")

    poses = [pose_inicial.copy()]
    for medicion in mediciones:
        poses.append(componer_poses_se2(poses[-1], medicion))
    return validar_trayectoria(np.asarray(poses), "trayectoria integrada")
```

#### Crear landmarks reales

Crea dos referencias conocidas y cuatro landmarks desconocidos.

```python
def crear_landmarks_reales():
    """Crea dos referencias conocidas y cuatro landmarks desconocidos."""

    return validar_landmarks(
        {
            "l0": np.array([-3.25, 2.15], dtype=float),
            "l1": np.array([3.05, -2.05], dtype=float),
            "l2": np.array([-3.55, -1.75], dtype=float),
            "l3": np.array([-0.85, 2.35], dtype=float),
            "l4": np.array([1.35, -2.20], dtype=float),
            "l5": np.array([3.75, 1.95], dtype=float),
        },
        "landmarks reales",
    )
```

#### Predecir observacion cartesiana

Predice la posición local 2D de un landmark desde una pose.

```python
def predecir_observacion_cartesiana(pose, landmark):
    """Predice la posición local 2D de un landmark desde una pose."""

    pose = validar_pose(pose)
    landmark = validar_landmark(landmark)
    return rotacion_2d(pose[2]).T @ (landmark - pose[:2])
```

#### Calcular rango rumbo

Calcula rango y rumbo de un landmark respecto a una pose.

```python
def calcular_rango_rumbo(pose, landmark):
    """Calcula rango y rumbo de un landmark respecto a una pose."""

    local = predecir_observacion_cartesiana(pose, landmark)
    rango = float(np.linalg.norm(local))
    rumbo = normalizar_angulo(np.arctan2(local[1], local[0]))
    return rango, rumbo
```

#### Landmark visible

Comprueba alcance y campo de visión para una observación.

```python
def landmark_visible(
    pose,
    landmark,
    campo_vision_grados=CAMPO_VISION_GRADOS,
    alcance_minimo=ALCANCE_MINIMO,
    alcance_maximo=ALCANCE_MAXIMO,
):
    """Comprueba alcance y campo de visión para una observación."""

    rango, rumbo = calcular_rango_rumbo(pose, landmark)
    semiangulo = np.deg2rad(float(campo_vision_grados)) / 2.0
    visible = (
        float(alcance_minimo) <= rango <= float(alcance_maximo)
        and abs(rumbo) <= semiangulo
    )
    return {
        "visible": bool(visible),
        "range": rango,
        "bearing": rumbo,
        "bearing_deg": float(np.rad2deg(rumbo)),
    }
```

#### Crear observaciones landmarks

Genera observaciones cartesianas locales deterministas.

```python
def crear_observaciones_landmarks(trayectoria_real, landmarks_reales):
    """Genera observaciones cartesianas locales deterministas."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    landmarks_reales = validar_landmarks(landmarks_reales, "landmarks reales")
    covarianza = crear_covarianza_diagonal(SIGMAS_OBSERVACION)
    informacion = calcular_matriz_informacion(covarianza)

    observaciones = []
    for indice_pose, pose in enumerate(trayectoria_real):
        for nombre_landmark, landmark in landmarks_reales.items():
            visibilidad = landmark_visible(pose, landmark)
            if not visibilidad["visible"]:
                continue

            ideal = predecir_observacion_cartesiana(pose, landmark)
            indice_landmark = int(nombre_landmark[1:])
            ruido = np.array(
                [
                    0.018 * np.sin(0.47 * (indice_pose + 1) * (indice_landmark + 1))
                    + 0.006 * np.cos(0.19 * (indice_pose + 2)),
                    0.016 * np.cos(0.39 * (indice_pose + 1) * (indice_landmark + 2))
                    - 0.005 * np.sin(0.23 * (indice_pose + 1)),
                ],
                dtype=float,
            )
            medida = validar_landmark(
                ideal + ruido,
                f"observación x{indice_pose}-{nombre_landmark}",
            )

            observaciones.append(
                {
                    "factor_name": f"obs_{indice_pose}_{nombre_landmark}",
                    "factor_type": "landmark_observation",
                    "pose_name": f"x{indice_pose}",
                    "landmark_name": nombre_landmark,
                    "variables": (f"x{indice_pose}", nombre_landmark),
                    "measurement": medida,
                    "true_measurement": ideal,
                    "covariance": covarianza.copy(),
                    "information": informacion.copy(),
                    "range": visibilidad["range"],
                    "bearing": visibilidad["bearing"],
                    "robust_kernel": {
                        "type": "huber",
                        "delta": DELTA_HUBER_OBSERVACION,
                    },
                }
            )

    observaciones.sort(
        key=lambda item: (
            int(item["pose_name"][1:]),
            int(item["landmark_name"][1:]),
        )
    )
    return observaciones
```

#### Contar observaciones por landmark

Cuenta cuántas poses observan cada landmark.

```python
def contar_observaciones_por_landmark(observaciones):
    """Cuenta cuántas poses observan cada landmark."""

    conteo = {}
    for observacion in observaciones:
        nombre = observacion["landmark_name"]
        conteo[nombre] = conteo.get(nombre, 0) + 1
    return conteo
```

#### Inicializar landmark desde observaciones

Inicializa un landmark promediando observaciones transformadas al mundo.

```python
def inicializar_landmark_desde_observaciones(
    nombre_landmark,
    observaciones,
    trayectoria_inicial,
):
    """Inicializa un landmark promediando observaciones transformadas al mundo."""

    trayectoria_inicial = validar_trayectoria(
        trayectoria_inicial,
        "trayectoria inicial",
    )
    candidatas = []
    for observacion in observaciones:
        if observacion["landmark_name"] != nombre_landmark:
            continue
        indice_pose = int(observacion["pose_name"][1:])
        pose = trayectoria_inicial[indice_pose]
        global_estimada = (
            pose[:2]
            + rotacion_2d(pose[2]) @ observacion["measurement"]
        )
        candidatas.append(global_estimada)

    if len(candidatas) < 2:
        raise ValueError(
            f"{nombre_landmark} necesita al menos dos observaciones para inicializarse."
        )

    estimacion = np.mean(np.asarray(candidatas, dtype=float), axis=0)
    indice = int(nombre_landmark[1:])
    sesgo = np.array(
        [
            0.18 * np.sin(0.73 * (indice + 1)),
            -0.16 * np.cos(0.51 * (indice + 1)),
        ],
        dtype=float,
    )
    return validar_landmark(estimacion + sesgo, f"inicial {nombre_landmark}")
```

#### Crear estimaciones iniciales landmarks

Mantiene fijos los conocidos e inicializa los desconocidos.

```python
def crear_estimaciones_iniciales_landmarks(
    landmarks_reales,
    observaciones,
    trayectoria_inicial,
):
    """Mantiene fijos los conocidos e inicializa los desconocidos."""

    landmarks_reales = validar_landmarks(landmarks_reales)
    resultado = {}
    for nombre, posicion in landmarks_reales.items():
        if nombre in LANDMARKS_CONOCIDOS:
            resultado[nombre] = posicion.copy()
        else:
            resultado[nombre] = inicializar_landmark_desde_observaciones(
                nombre,
                observaciones,
                trayectoria_inicial,
            )
    return validar_landmarks(resultado, "landmarks iniciales")
```

### 6.4.45.3. Construcción y gestión del grafo

El grafo contiene veinte nodos:

```text
14 poses

6 landmarks
```

Las aristas binarias son:

```text
13 odometrías

46 observaciones
```

El prior se almacena como un factor unario sobre `x0`.

Los landmarks `l0` y `l1` están marcados como fijos. Los demás forman parte de `variable_order`.

#### Creación del grafo pose-landmark

Construye un grafo con poses, landmarks, odometría y observaciones.

```python
def crear_pose_landmark_graph(
    trayectoria_real,
    trayectoria_inicial,
    landmarks_reales,
    landmarks_iniciales,
    odometria,
    observaciones,
):
    """Construye un grafo con poses, landmarks, odometría y observaciones."""

    trayectoria_real = validar_trayectoria(trayectoria_real, "trayectoria real")
    trayectoria_inicial = validar_trayectoria(
        trayectoria_inicial,
        "trayectoria inicial",
    )
    landmarks_reales = validar_landmarks(landmarks_reales, "landmarks reales")
    landmarks_iniciales = validar_landmarks(
        landmarks_iniciales,
        "landmarks iniciales",
    )
    if trayectoria_real.shape != trayectoria_inicial.shape:
        raise ValueError("Las trayectorias deben tener la misma forma.")
    if set(landmarks_reales) != set(landmarks_iniciales):
        raise ValueError("Los diccionarios de landmarks deben coincidir.")

    graph = nx.Graph()

    for indice, (pose_real, pose_inicial) in enumerate(
        zip(trayectoria_real, trayectoria_inicial)
    ):
        graph.add_node(
            f"x{indice}",
            index=indice,
            node_type="pose",
            dimension=3,
            fixed=False,
            true_pose=pose_real.copy(),
            initial_estimate=pose_inicial.copy(),
            estimate=pose_inicial.copy(),
            is_prior=indice == 0,
        )

    for nombre, posicion_real in landmarks_reales.items():
        fijo = nombre in LANDMARKS_CONOCIDOS
        graph.add_node(
            nombre,
            index=int(nombre[1:]),
            node_type="landmark",
            dimension=2,
            fixed=fijo,
            landmark_kind="known" if fijo else "unknown",
            true_position=posicion_real.copy(),
            initial_estimate=landmarks_iniciales[nombre].copy(),
            estimate=landmarks_iniciales[nombre].copy(),
            observation_count=0,
        )

    cov_prior = crear_covarianza_diagonal(SIGMAS_PRIOR_POSE)
    cov_odom = crear_covarianza_diagonal(SIGMAS_ODOMETRIA)

    prior = {
        "factor_name": "prior_x0",
        "factor_type": "pose_prior",
        "variables": ("x0",),
        "measurement": trayectoria_real[0].copy(),
        "covariance": cov_prior.copy(),
        "information": calcular_matriz_informacion(cov_prior),
        "robust_kernel": None,
    }

    factor_order = []
    for indice, medicion in enumerate(odometria["measured"], start=1):
        nombre = f"odom_{indice - 1}_{indice}"
        graph.add_edge(
            f"x{indice - 1}",
            f"x{indice}",
            factor_name=nombre,
            factor_type="odometry",
            variables=(f"x{indice - 1}", f"x{indice}"),
            measurement=medicion.copy(),
            true_measurement=odometria["ideal"][indice - 1].copy(),
            covariance=cov_odom.copy(),
            information=calcular_matriz_informacion(cov_odom),
            robust_kernel=None,
        )
        factor_order.append(nombre)

    observation_order = []
    for observacion in observaciones:
        datos = dict(observacion)
        nombre = datos.pop("factor_name")
        pose_name = datos["pose_name"]
        landmark_name = datos["landmark_name"]
        graph.add_edge(
            pose_name,
            landmark_name,
            factor_name=nombre,
            **datos,
        )
        graph.nodes[landmark_name]["observation_count"] += 1
        factor_order.append(nombre)
        observation_order.append(nombre)

    variable_order = [f"x{i}" for i in range(len(trayectoria_real))]
    variable_order.extend(LANDMARKS_DESCONOCIDOS)

    variable_slices = {}
    cursor = 0
    for nombre in variable_order:
        dimension = int(graph.nodes[nombre]["dimension"])
        variable_slices[nombre] = slice(cursor, cursor + dimension)
        cursor += dimension

    graph.graph.update(
        {
            "prior": prior,
            "variable_order": variable_order,
            "variable_slices": variable_slices,
            "factor_order": factor_order,
            "observation_order": observation_order,
            "state_dimension": cursor,
            "pose_dimension": 3 * len(trayectoria_real),
            "known_landmarks": list(LANDMARKS_CONOCIDOS),
            "unknown_landmarks": list(LANDMARKS_DESCONOCIDOS),
            "reference_frame": "x0",
            "description": "Grafo SLAM 2D con poses y landmarks",
        }
    )
    return graph
```

#### Obtener factor

Recupera un factor por su nombre estable.

```python
def obtener_factor(graph, factor_name):
    """Recupera un factor por su nombre estable."""

    if factor_name == "prior_x0":
        return dict(graph.graph["prior"])

    for _, _, data in graph.edges(data=True):
        if data.get("factor_name") == factor_name:
            return dict(data)
    raise KeyError(f"No existe el factor {factor_name!r}.")
```

#### Obtener estado

Extrae poses y landmarks del grafo.

```python
def obtener_estado(graph, atributo_pose="estimate", atributo_landmark="estimate"):
    """Extrae poses y landmarks del grafo."""

    poses = np.asarray(
        [
            validar_pose(graph.nodes[f"x{i}"][atributo_pose], f"x{i}")
            for i in range(NUMERO_POSES)
        ],
        dtype=float,
    )
    landmarks = {
        nombre: validar_landmark(graph.nodes[nombre][atributo_landmark], nombre)
        for nombre in sorted(
            [n for n, d in graph.nodes(data=True) if d["node_type"] == "landmark"],
            key=lambda item: int(item[1:]),
        )
    }
    return {"poses": poses, "landmarks": landmarks}
```

#### Copiar estado

Crea una copia profunda y validada del estado geométrico.

```python
def copiar_estado(estado):
    """Crea una copia profunda y validada del estado geométrico."""

    return {
        "poses": validar_trayectoria(estado["poses"], "poses del estado"),
        "landmarks": validar_landmarks(
            estado["landmarks"],
            "landmarks del estado",
        ),
    }
```

#### Actualizar estimaciones grafo

Copia un estado optimizado a los atributos estimate del grafo.

```python
def actualizar_estimaciones_grafo(graph, estado):
    """Copia un estado optimizado a los atributos estimate del grafo."""

    estado = copiar_estado(estado)
    for indice, pose in enumerate(estado["poses"]):
        graph.nodes[f"x{indice}"]["estimate"] = pose.copy()
    for nombre, landmark in estado["landmarks"].items():
        if graph.nodes[nombre]["fixed"]:
            if not np.allclose(
                landmark,
                graph.nodes[nombre]["true_position"],
                atol=1e-12,
            ):
                raise ValueError("Un landmark conocido no puede desplazarse.")
        graph.nodes[nombre]["estimate"] = landmark.copy()
```

### 6.4.45.4. Residuos, robustez y jacobianos

El sistema global se construye a partir de los residuos de todos los factores.

$$
H=J^T\Omega J
$$

$$
g=J^T\Omega e
$$

Las observaciones utilizan Huber para limitar la influencia de residuos extremos.

Los jacobianos se calculan mediante diferencias centrales con:

$$
\varepsilon=10^{-7}
$$

#### Calcular residuo prior pose

Calcula el residuo de un prior de pose.

```python
def calcular_residuo_prior_pose(medicion, pose):
    """Calcula el residuo de un prior de pose."""

    return calcular_movimiento_relativo(
        validar_pose(medicion, "medición prior"),
        validar_pose(pose, "pose prior"),
    )
```

#### Calcular prediccion odometria

Predice una medición odométrica relativa.

```python
def calcular_prediccion_odometria(pose_origen, pose_destino):
    """Predice una medición odométrica relativa."""

    return calcular_movimiento_relativo(pose_origen, pose_destino)
```

#### Calcular residuo odometria

Compara una odometría medida con su predicción.

```python
def calcular_residuo_odometria(medicion, pose_origen, pose_destino):
    """Compara una odometría medida con su predicción."""

    prediccion = calcular_prediccion_odometria(pose_origen, pose_destino)
    return calcular_movimiento_relativo(
        validar_pose(medicion, "medición odométrica"),
        prediccion,
    )
```

#### Calcular residuo observacion

Calcula el error cartesiano local pose-landmark.

```python
def calcular_residuo_observacion(medicion, pose, landmark):
    """Calcula el error cartesiano local pose-landmark."""

    medicion = validar_landmark(medicion, "medición de landmark")
    prediccion = predecir_observacion_cartesiana(pose, landmark)
    return validar_landmark(
        prediccion - medicion,
        "residuo pose-landmark",
    )
```

#### Calcular residuo factor

Calcula el residuo de prior, odometría u observación.

```python
def calcular_residuo_factor(graph, factor_name, estado):
    """Calcula el residuo de prior, odometría u observación."""

    estado = copiar_estado(estado)
    factor = obtener_factor(graph, factor_name)
    tipo = factor["factor_type"]

    if tipo == "pose_prior":
        indice = int(factor["variables"][0][1:])
        return calcular_residuo_prior_pose(
            factor["measurement"],
            estado["poses"][indice],
        )

    if tipo == "odometry":
        origen, destino = factor["variables"]
        return calcular_residuo_odometria(
            factor["measurement"],
            estado["poses"][int(origen[1:])],
            estado["poses"][int(destino[1:])],
        )

    if tipo == "landmark_observation":
        pose_name, landmark_name = factor["variables"]
        return calcular_residuo_observacion(
            factor["measurement"],
            estado["poses"][int(pose_name[1:])],
            estado["landmarks"][landmark_name],
        )

    raise ValueError(f"Tipo de factor desconocido: {tipo!r}")
```

#### Peso robusto de Huber

Calcula el peso IRLS de Huber desde una norma de Mahalanobis.

```python
def calcular_peso_huber(residuo, informacion, delta):
    """Calcula el peso IRLS de Huber desde una norma de Mahalanobis."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta or norma <= 1e-12:
        return 1.0
    return float(delta / norma)
```

#### Coste robusto de Huber

Calcula el coste de Huber asociado a un factor.

```python
def calcular_coste_huber(residuo, informacion, delta):
    """Calcula el coste de Huber asociado a un factor."""

    residuo = np.asarray(residuo, dtype=float)
    informacion = np.asarray(informacion, dtype=float)
    delta = float(delta)
    norma = float(np.sqrt(max(residuo.T @ informacion @ residuo, 0.0)))
    if norma <= delta:
        return 0.5 * norma**2
    return float(delta * (norma - 0.5 * delta))
```

#### Aplicar perturbacion variable

Perturba una pose o landmark variable dentro de una copia del estado.

```python
def aplicar_perturbacion_variable(graph, estado, nombre_variable, incremento):
    """Perturba una pose o landmark variable dentro de una copia del estado."""

    resultado = copiar_estado(estado)
    datos = graph.nodes[nombre_variable]
    if datos["node_type"] == "pose":
        indice = int(nombre_variable[1:])
        resultado["poses"][indice] = aplicar_incremento_pose(
            resultado["poses"][indice],
            incremento,
        )
    elif datos["node_type"] == "landmark":
        if datos["fixed"]:
            raise ValueError("No se puede perturbar un landmark conocido.")
        resultado["landmarks"][nombre_variable] = aplicar_incremento_landmark(
            resultado["landmarks"][nombre_variable],
            incremento,
        )
    else:
        raise ValueError("Tipo de variable desconocido.")
    return resultado
```

#### Calcular jacobianos locales numericos

Calcula los bloques jacobianos mediante diferencias centrales.

```python
def calcular_jacobianos_locales_numericos(
    graph,
    factor_name,
    estado,
    epsilon=EPSILON_JACOBIANO,
):
    """Calcula los bloques jacobianos mediante diferencias centrales."""

    estado = copiar_estado(estado)
    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    factor = obtener_factor(graph, factor_name)
    dimension_residuo = len(calcular_residuo_factor(graph, factor_name, estado))
    bloques = {}

    for nombre in factor["variables"]:
        datos = graph.nodes[nombre]
        if datos.get("fixed", False):
            continue
        dimension = int(datos["dimension"])
        bloque = np.zeros((dimension_residuo, dimension), dtype=float)

        for componente in range(dimension):
            delta = np.zeros(dimension, dtype=float)
            delta[componente] = epsilon
            estado_mas = aplicar_perturbacion_variable(
                graph,
                estado,
                nombre,
                delta,
            )
            estado_menos = aplicar_perturbacion_variable(
                graph,
                estado,
                nombre,
                -delta,
            )
            residuo_mas = calcular_residuo_factor(
                graph,
                factor_name,
                estado_mas,
            )
            residuo_menos = calcular_residuo_factor(
                graph,
                factor_name,
                estado_menos,
            )
            diferencia = residuo_mas - residuo_menos
            if dimension_residuo == 3:
                diferencia[2] = normalizar_angulo(diferencia[2])
            bloque[:, componente] = diferencia / (2.0 * epsilon)

        bloques[nombre] = bloque

    return bloques
```

#### Seleccionar factores

Selecciona factores para estudiar anclaje y libertad de gauge.

```python
def seleccionar_factores(
    graph,
    incluir_prior=True,
    incluir_observaciones_conocidas=True,
):
    """Selecciona factores para estudiar anclaje y libertad de gauge."""

    factores = list(graph.graph["factor_order"])
    if not incluir_observaciones_conocidas:
        filtrados = []
        for nombre in factores:
            factor = obtener_factor(graph, nombre)
            if (
                factor["factor_type"] == "landmark_observation"
                and factor["landmark_name"] in graph.graph["known_landmarks"]
            ):
                continue
            filtrados.append(nombre)
        factores = filtrados
    if incluir_prior:
        factores = ["prior_x0"] + factores
    return factores
```

#### Ensamblar sistema

Ensambla residuos, J, información efectiva, H, g y costes.

```python
def ensamblar_sistema(
    graph,
    estado,
    incluir_prior=True,
    incluir_observaciones_conocidas=True,
    usar_robustez=True,
):
    """Ensambla residuos, J, información efectiva, H, g y costes."""

    estado = copiar_estado(estado)
    factores = seleccionar_factores(
        graph,
        incluir_prior=incluir_prior,
        incluir_observaciones_conocidas=incluir_observaciones_conocidas,
    )
    dimensiones = [
        len(calcular_residuo_factor(graph, nombre, estado))
        for nombre in factores
    ]
    numero_filas = int(sum(dimensiones))
    numero_columnas = int(graph.graph["state_dimension"])

    residual = np.zeros(numero_filas, dtype=float)
    jacobiano = np.zeros((numero_filas, numero_columnas), dtype=float)
    informacion = np.zeros((numero_filas, numero_filas), dtype=float)
    factor_slices = {}
    robust_weights = {}
    cost_by_type = {
        "pose_prior": 0.0,
        "odometry": 0.0,
        "landmark_observation_known": 0.0,
        "landmark_observation_unknown": 0.0,
    }

    fila = 0
    for factor_name, dimension in zip(factores, dimensiones):
        filas = slice(fila, fila + dimension)
        fila += dimension
        factor = obtener_factor(graph, factor_name)
        residuo = calcular_residuo_factor(graph, factor_name, estado)
        residual[filas] = residuo

        peso = 1.0
        kernel = factor.get("robust_kernel")
        if usar_robustez and kernel and kernel.get("type") == "huber":
            peso = calcular_peso_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
            coste_factor = calcular_coste_huber(
                residuo,
                factor["information"],
                kernel["delta"],
            )
        else:
            coste_factor = 0.5 * float(
                residuo.T @ factor["information"] @ residuo
            )

        informacion[filas, filas] = peso * factor["information"]
        robust_weights[factor_name] = peso

        tipo_coste = factor["factor_type"]
        if tipo_coste == "landmark_observation":
            tipo_coste += (
                "_known"
                if factor["landmark_name"] in graph.graph["known_landmarks"]
                else "_unknown"
            )
        cost_by_type[tipo_coste] += coste_factor

        bloques = calcular_jacobianos_locales_numericos(
            graph,
            factor_name,
            estado,
        )
        for variable, bloque in bloques.items():
            columnas = graph.graph["variable_slices"][variable]
            jacobiano[filas, columnas] = bloque

        factor_slices[factor_name] = filas

    hessiana = jacobiano.T @ informacion @ jacobiano
    gradiente = jacobiano.T @ informacion @ residual
    coste = float(sum(cost_by_type.values()))

    return {
        "factor_order": factores,
        "factor_slices": factor_slices,
        "residual": residual,
        "jacobian": jacobiano,
        "information": informacion,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": coste,
        "cost_by_type": cost_by_type,
        "robust_weights": robust_weights,
    }
```

#### Calcular coste total

Calcula el coste robusto del grafo completo.

```python
def calcular_coste_total(graph, estado):
    """Calcula el coste robusto del grafo completo."""

    return float(ensamblar_sistema(graph, estado)["cost"])
```

#### Aplicar incremento estado

Aplica un vector global de incrementos locales.

```python
def aplicar_incremento_estado(graph, estado, incremento):
    """Aplica un vector global de incrementos locales."""

    estado = copiar_estado(estado)
    incremento = np.asarray(incremento, dtype=float)
    if incremento.shape != (graph.graph["state_dimension"],):
        raise ValueError("La dimensión del incremento no coincide con el estado.")
    if not np.all(np.isfinite(incremento)):
        raise ValueError("El incremento debe ser finito.")

    resultado = copiar_estado(estado)
    for nombre in graph.graph["variable_order"]:
        delta = incremento[graph.graph["variable_slices"][nombre]]
        resultado = aplicar_perturbacion_variable(
            graph,
            resultado,
            nombre,
            delta,
        )
    return resultado
```

### 6.4.45.5. Métricas, anclaje y estructura algebraica

Las métricas separan:

```text
error de poses

error angular

error de landmarks desconocidos

error de observaciones
```

El análisis de anclaje compara tres sistemas:

```text
solo restricciones relativas

restricciones con landmarks conocidos

sistema completo con prior
```

El complemento de Schur elimina temporalmente los incrementos de landmarks desconocidos.

#### Calcular metricas poses

Calcula errores de posición y orientación de las poses.

```python
def calcular_metricas_poses(trayectoria_real, trayectoria):
    """Calcula errores de posición y orientación de las poses."""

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

#### Calcular metricas landmarks

Calcula errores de posición para landmarks seleccionados.

```python
def calcular_metricas_landmarks(
    landmarks_reales,
    landmarks_estimados,
    nombres=LANDMARKS_DESCONOCIDOS,
):
    """Calcula errores de posición para landmarks seleccionados."""

    reales = validar_landmarks(landmarks_reales, "landmarks reales")
    estimados = validar_landmarks(landmarks_estimados, "landmarks estimados")
    errores = {
        nombre: float(np.linalg.norm(estimados[nombre] - reales[nombre]))
        for nombre in nombres
    }
    valores = np.asarray(list(errores.values()), dtype=float)
    return {
        "errors": errores,
        "rmse": float(np.sqrt(np.mean(valores**2))),
        "mae": float(np.mean(valores)),
        "max": float(np.max(valores)),
    }
```

#### Calcular metricas observaciones

Calcula RMSE cartesiano de todos los factores pose-landmark.

```python
def calcular_metricas_observaciones(graph, estado):
    """Calcula RMSE cartesiano de todos los factores pose-landmark."""

    residuos = []
    conocidos = []
    desconocidos = []
    for nombre in graph.graph["observation_order"]:
        factor = obtener_factor(graph, nombre)
        residuo = calcular_residuo_factor(graph, nombre, estado)
        norma = float(np.linalg.norm(residuo))
        residuos.append(norma)
        if factor["landmark_name"] in graph.graph["known_landmarks"]:
            conocidos.append(norma)
        else:
            desconocidos.append(norma)

    def rmse(valores):
        valores = np.asarray(valores, dtype=float)
        return float(np.sqrt(np.mean(valores**2))) if len(valores) else 0.0

    return {
        "errors": np.asarray(residuos, dtype=float),
        "rmse": rmse(residuos),
        "known_rmse": rmse(conocidos),
        "unknown_rmse": rmse(desconocidos),
        "max": float(np.max(residuos)) if residuos else 0.0,
    }
```

#### Analizar anclaje

Compara gauge relativo, anclaje por landmarks conocidos y prior.

```python
def analizar_anclaje(graph, estado):
    """Compara gauge relativo, anclaje por landmarks conocidos y prior."""

    relativo = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=False,
        incluir_observaciones_conocidas=False,
    )["jacobian"]
    referencias = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=False,
        incluir_observaciones_conocidas=True,
    )["jacobian"]
    completo = ensamblar_sistema(
        graph,
        estado,
        incluir_prior=True,
        incluir_observaciones_conocidas=True,
    )["jacobian"]

    def info(matriz):
        rango = int(np.linalg.matrix_rank(matriz, tol=1e-7))
        dimension = matriz.shape[1]
        return {
            "shape": matriz.shape,
            "rank": rango,
            "nullity": dimension - rango,
        }

    return {
        "relative_only": info(relativo),
        "known_landmarks": info(referencias),
        "full": info(completo),
    }
```

#### Complemento de Schur

Elimina los incrementos de landmarks desconocidos del sistema.

```python
def calcular_complemento_schur(graph, sistema):
    """Elimina los incrementos de landmarks desconocidos del sistema."""

    hessiana = np.asarray(sistema["hessian"], dtype=float)
    gradiente = np.asarray(sistema["gradient"], dtype=float)
    dimension_poses = int(graph.graph["pose_dimension"])

    h_pp = hessiana[:dimension_poses, :dimension_poses]
    h_pl = hessiana[:dimension_poses, dimension_poses:]
    h_lp = hessiana[dimension_poses:, :dimension_poses]
    h_ll = hessiana[dimension_poses:, dimension_poses:]
    g_p = gradiente[:dimension_poses]
    g_l = gradiente[dimension_poses:]

    if h_ll.size == 0:
        raise ValueError("No existen landmarks variables para eliminar.")

    h_ll_regularizada = h_ll + 1e-10 * np.eye(h_ll.shape[0])
    solucion_hlp = np.linalg.solve(h_ll_regularizada, h_lp)
    solucion_gl = np.linalg.solve(h_ll_regularizada, g_l)

    h_reducida = h_pp - h_pl @ solucion_hlp
    g_reducido = g_p - h_pl @ solucion_gl
    return {
        "H_pp": h_pp,
        "H_pl": h_pl,
        "H_lp": h_lp,
        "H_ll": h_ll,
        "g_p": g_p,
        "g_l": g_l,
        "reduced_hessian": h_reducida,
        "reduced_gradient": g_reducido,
        "pose_dimension": dimension_poses,
        "landmark_dimension": h_ll.shape[0],
        "full_dimension": hessiana.shape[0],
    }
```

### 6.4.45.6. Optimización y resultado

La optimización resuelve iterativamente:

$$
\left(
H+\lambda D
\right)
\Delta Y
=
-g
$$

El estado contiene incrementos de poses y landmarks desconocidos.

Los landmarks conocidos no reciben incrementos.

#### Resolución de Levenberg-Marquardt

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
        raise ValueError("El gradiente tiene una dimensión incorrecta.")
    if not np.isfinite(damping) or damping <= 0.0:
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

#### Optimización conjunta

Optimiza poses y landmarks desconocidos con Levenberg-Marquardt.

```python
def optimizar_grafo_landmarks(graph, estado_inicial, max_iteraciones=MAX_ITERACIONES):
    """Optimiza poses y landmarks desconocidos con Levenberg-Marquardt."""

    estado = copiar_estado(estado_inicial)
    damping = LAMBDA_INICIAL
    history = []
    converged = False
    estado_real = obtener_estado(graph, "true_pose", "true_position")

    for iteration in range(int(max_iteraciones)):
        sistema = ensamblar_sistema(graph, estado)
        coste_antes = sistema["cost"]
        gradiente_norma = float(np.linalg.norm(sistema["gradient"]))
        aceptado = False
        mejor_intento = None

        for intento in range(12):
            incremento = resolver_incremento_lm(
                sistema["hessian"],
                sistema["gradient"],
                damping,
            )
            norma_incremento = float(np.linalg.norm(incremento))
            candidato = aplicar_incremento_estado(graph, estado, incremento)
            sistema_candidato = ensamblar_sistema(graph, candidato)
            coste_candidato = sistema_candidato["cost"]

            mejor_intento = {
                "iteration": iteration,
                "attempt": intento,
                "state_before": copiar_estado(estado),
                "state_candidate": copiar_estado(candidato),
                "cost_before": coste_antes,
                "cost_candidate": coste_candidato,
                "damping": damping,
                "step_norm": norma_incremento,
                "gradient_norm": gradiente_norma,
                "accepted": coste_candidato < coste_antes,
            }

            if coste_candidato < coste_antes:
                estado = candidato
                damping = max(damping * 0.32, 1e-10)
                aceptado = True
                break

            damping = min(damping * 8.0, 1e12)

        if mejor_intento is None:
            raise RuntimeError("No se evaluó ningún paso de optimización.")

        sistema_despues = ensamblar_sistema(graph, estado)
        metricas_poses = calcular_metricas_poses(
            estado_real["poses"],
            estado["poses"],
        )
        metricas_landmarks = calcular_metricas_landmarks(
            estado_real["landmarks"],
            estado["landmarks"],
        )
        metricas_observaciones = calcular_metricas_observaciones(graph, estado)

        mejor_intento.update(
            {
                "state_after": copiar_estado(estado),
                "cost_after": sistema_despues["cost"],
                "cost_by_type_after": dict(sistema_despues["cost_by_type"]),
                "accepted": aceptado,
                "damping_after": damping,
                "pose_rmse_after": metricas_poses["position_rmse"],
                "angle_rmse_after_deg": metricas_poses["orientation_rmse_deg"],
                "landmark_rmse_after": metricas_landmarks["rmse"],
                "observation_rmse_after": metricas_observaciones["rmse"],
                "minimum_observation_weight": min(
                    sistema_despues["robust_weights"].values()
                ),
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
        "initial_state": copiar_estado(estado_inicial),
        "optimized_state": copiar_estado(estado),
        "history": history,
        "iterations": len(history),
        "converged": converged,
        "final_system": ensamblar_sistema(graph, estado),
    }
```

#### Construcción del resultado completo

Construye, optimiza y resume el ejemplo completo.

```python
def crear_resultado_landmarks_slam():
    """Construye, optimiza y resume el ejemplo completo."""

    trayectoria_real = crear_trayectoria_real()
    odometria = crear_mediciones_odometria(trayectoria_real)
    trayectoria_inicial = integrar_odometria(
        trayectoria_real[0],
        odometria["measured"],
    )
    landmarks_reales = crear_landmarks_reales()
    observaciones = crear_observaciones_landmarks(
        trayectoria_real,
        landmarks_reales,
    )
    landmarks_iniciales = crear_estimaciones_iniciales_landmarks(
        landmarks_reales,
        observaciones,
        trayectoria_inicial,
    )
    graph = crear_pose_landmark_graph(
        trayectoria_real,
        trayectoria_inicial,
        landmarks_reales,
        landmarks_iniciales,
        odometria,
        observaciones,
    )

    estado_real = obtener_estado(graph, "true_pose", "true_position")
    estado_inicial = obtener_estado(graph, "initial_estimate", "initial_estimate")
    sistema_inicial = ensamblar_sistema(graph, estado_inicial)
    metricas_poses_iniciales = calcular_metricas_poses(
        estado_real["poses"],
        estado_inicial["poses"],
    )
    metricas_landmarks_iniciales = calcular_metricas_landmarks(
        estado_real["landmarks"],
        estado_inicial["landmarks"],
    )
    metricas_observaciones_iniciales = calcular_metricas_observaciones(
        graph,
        estado_inicial,
    )

    optimization = optimizar_grafo_landmarks(graph, estado_inicial)
    estado_optimizado = optimization["optimized_state"]
    actualizar_estimaciones_grafo(graph, estado_optimizado)
    sistema_final = ensamblar_sistema(graph, estado_optimizado)
    metricas_poses_finales = calcular_metricas_poses(
        estado_real["poses"],
        estado_optimizado["poses"],
    )
    metricas_landmarks_finales = calcular_metricas_landmarks(
        estado_real["landmarks"],
        estado_optimizado["landmarks"],
    )
    metricas_observaciones_finales = calcular_metricas_observaciones(
        graph,
        estado_optimizado,
    )
    anclaje = analizar_anclaje(graph, estado_optimizado)
    schur = calcular_complemento_schur(graph, sistema_final)

    return {
        "graph": graph,
        "true_state": estado_real,
        "initial_state": estado_inicial,
        "optimized_state": estado_optimizado,
        "odometry": odometria,
        "observations": observaciones,
        "observation_counts": contar_observaciones_por_landmark(observaciones),
        "initial_system": sistema_inicial,
        "final_system": sistema_final,
        "initial_pose_metrics": metricas_poses_iniciales,
        "final_pose_metrics": metricas_poses_finales,
        "initial_landmark_metrics": metricas_landmarks_iniciales,
        "final_landmark_metrics": metricas_landmarks_finales,
        "initial_observation_metrics": metricas_observaciones_iniciales,
        "final_observation_metrics": metricas_observaciones_finales,
        "optimization": optimization,
        "anchoring": anclaje,
        "schur": schur,
    }
```

### 6.4.45.7. Validaciones finales

Las validaciones comprueban la geometría, la topología, las dimensiones matriciales, el anclaje y la disminución de los errores.

#### Validar visibilidad

Comprueba visibilidad y redundancia de las observaciones.

```python
def validar_visibilidad(resultado):
    """Comprueba visibilidad y redundancia de las observaciones."""

    conteo = resultado["observation_counts"]
    for nombre in resultado["true_state"]["landmarks"]:
        if conteo.get(nombre, 0) < 2:
            raise ValueError(f"{nombre} debe observarse al menos dos veces.")

    for observacion in resultado["observations"]:
        indice_pose = int(observacion["pose_name"][1:])
        visibilidad = landmark_visible(
            resultado["true_state"]["poses"][indice_pose],
            resultado["true_state"]["landmarks"][observacion["landmark_name"]],
        )
        if not visibilidad["visible"]:
            raise ValueError("Se ha almacenado una observación fuera de visibilidad.")
```

#### Validar grafo

Comprueba nodos, factores, tipos y conectividad.

```python
def validar_grafo(resultado):
    """Comprueba nodos, factores, tipos y conectividad."""

    graph = resultado["graph"]
    if graph.number_of_nodes() != NUMERO_POSES + 6:
        raise ValueError("Debe existir un nodo por pose y landmark.")
    if len(graph.graph["known_landmarks"]) != 2:
        raise ValueError("Deben existir dos landmarks conocidos.")
    if len(graph.graph["unknown_landmarks"]) != 4:
        raise ValueError("Deben existir cuatro landmarks desconocidos.")
    if graph.graph["state_dimension"] != 3 * NUMERO_POSES + 2 * 4:
        raise ValueError("La dimensión global del estado es incorrecta.")
    if not nx.is_connected(graph):
        raise ValueError("El grafo pose-landmark debe ser conectado.")

    for nombre in graph.graph["known_landmarks"]:
        datos = graph.nodes[nombre]
        if not datos["fixed"] or nombre in graph.graph["variable_order"]:
            raise ValueError("Un landmark conocido debe permanecer fuera del estado.")
    for nombre in graph.graph["unknown_landmarks"]:
        datos = graph.nodes[nombre]
        if datos["fixed"] or nombre not in graph.graph["variable_order"]:
            raise ValueError("Un landmark desconocido debe ser variable.")

    for factor_name in ["prior_x0"] + graph.graph["factor_order"]:
        factor = obtener_factor(graph, factor_name)
        cov = factor["covariance"]
        info = factor["information"]
        if not np.allclose(cov @ info, np.eye(len(cov)), atol=1e-9):
            raise ValueError("Covarianza e información no son inversas.")
        for variable in factor["variables"]:
            if variable not in graph:
                raise ValueError("Un factor referencia una variable inexistente.")
```

#### Validar sistema

Valida dimensiones, ensamblaje, gauge y complemento de Schur.

```python
def validar_sistema(resultado):
    """Valida dimensiones, ensamblaje, gauge y complemento de Schur."""

    graph = resultado["graph"]
    sistema = resultado["final_system"]
    j = sistema["jacobian"]
    h = sistema["hessian"]
    omega = sistema["information"]
    e = sistema["residual"]
    g = sistema["gradient"]

    expected_columns = graph.graph["state_dimension"]
    expected_rows = 3 + 3 * (NUMERO_POSES - 1) + 2 * len(resultado["observations"])
    if j.shape != (expected_rows, expected_columns):
        raise ValueError("La forma del jacobiano global es incorrecta.")
    if h.shape != (expected_columns, expected_columns):
        raise ValueError("La forma de la Hessiana es incorrecta.")
    if not np.allclose(h, h.T, atol=1e-8):
        raise ValueError("La Hessiana debe ser simétrica.")
    if not np.allclose(h, j.T @ omega @ j, atol=1e-8):
        raise ValueError("H no coincide con JᵀΩJ.")
    if not np.allclose(g, j.T @ omega @ e, atol=1e-8):
        raise ValueError("g no coincide con JᵀΩe.")

    anclaje = resultado["anchoring"]
    if anclaje["relative_only"]["nullity"] != 3:
        raise ValueError("El sistema relativo debe conservar tres grados de gauge.")
    if anclaje["known_landmarks"]["nullity"] != 0:
        raise ValueError("Los landmarks conocidos deben eliminar el gauge.")
    if anclaje["full"]["nullity"] != 0:
        raise ValueError("El sistema completo debe tener rango total.")

    schur = resultado["schur"]
    if schur["pose_dimension"] != 3 * NUMERO_POSES:
        raise ValueError("La dimensión de poses en Schur es incorrecta.")
    if schur["landmark_dimension"] != 2 * len(LANDMARKS_DESCONOCIDOS):
        raise ValueError("La dimensión de landmarks en Schur es incorrecta.")
    if schur["reduced_hessian"].shape != (
        3 * NUMERO_POSES,
        3 * NUMERO_POSES,
    ):
        raise ValueError("La Hessiana reducida tiene una forma incorrecta.")
    if not np.allclose(
        schur["reduced_hessian"],
        schur["reduced_hessian"].T,
        atol=1e-7,
    ):
        raise ValueError("La Hessiana reducida debe ser simétrica.")
```

#### Validar optimizacion

Comprueba que el ajuste mejora trayectoria, landmarks y observaciones.

```python
def validar_optimizacion(resultado):
    """Comprueba que el ajuste mejora trayectoria, landmarks y observaciones."""

    if resultado["final_system"]["cost"] >= resultado["initial_system"]["cost"]:
        raise ValueError("El coste final debe ser menor que el inicial.")
    if (
        resultado["final_pose_metrics"]["position_rmse"]
        >= resultado["initial_pose_metrics"]["position_rmse"]
    ):
        raise ValueError("El RMSE de poses debe disminuir.")
    if (
        resultado["final_landmark_metrics"]["rmse"]
        >= resultado["initial_landmark_metrics"]["rmse"]
    ):
        raise ValueError("El RMSE de landmarks debe disminuir.")
    if (
        resultado["final_observation_metrics"]["rmse"]
        >= resultado["initial_observation_metrics"]["rmse"]
    ):
        raise ValueError("El error de observación debe disminuir.")

    for nombre in LANDMARKS_CONOCIDOS:
        if not np.allclose(
            resultado["initial_state"]["landmarks"][nombre],
            resultado["optimized_state"]["landmarks"][nombre],
            atol=1e-12,
        ):
            raise ValueError("Los landmarks conocidos no deben moverse.")

    costes = [
        entrada["cost_after"]
        for entrada in resultado["optimization"]["history"]
        if entrada["accepted"]
    ]
    if any(b >= a for a, b in zip(costes[:-1], costes[1:])):
        raise ValueError("Los costes aceptados deben disminuir estrictamente.")
```

#### Validar resultados

Ejecuta todas las validaciones y devuelve un resumen.

```python
def validar_resultados(resultado, states):
    """Ejecuta todas las validaciones y devuelve un resumen."""

    validar_visibilidad(resultado)
    validar_grafo(resultado)
    validar_sistema(resultado)
    validar_optimizacion(resultado)

    if len(states) < 60:
        raise ValueError("La demostración necesita suficientes estados didácticos.")
    if states[-1]["phase"] != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if states[-1]["current_state"] is None:
        raise ValueError("El resumen debe contener el estado optimizado.")

    graph = resultado["graph"]
    return {
        "pose_count": NUMERO_POSES,
        "landmark_count": 6,
        "known_landmark_count": len(LANDMARKS_CONOCIDOS),
        "unknown_landmark_count": len(LANDMARKS_DESCONOCIDOS),
        "odometry_count": NUMERO_POSES - 1,
        "observation_count": len(resultado["observations"]),
        "observation_counts": dict(resultado["observation_counts"]),
        "state_dimension": graph.graph["state_dimension"],
        "factor_count": 1 + len(graph.graph["factor_order"]),
        "state_count": len(states),
        "iterations": resultado["optimization"]["iterations"],
        "converged": resultado["optimization"]["converged"],
        "initial_cost": resultado["initial_system"]["cost"],
        "final_cost": resultado["final_system"]["cost"],
        "initial_pose_rmse": resultado["initial_pose_metrics"]["position_rmse"],
        "final_pose_rmse": resultado["final_pose_metrics"]["position_rmse"],
        "initial_angle_rmse_deg": resultado["initial_pose_metrics"]["orientation_rmse_deg"],
        "final_angle_rmse_deg": resultado["final_pose_metrics"]["orientation_rmse_deg"],
        "initial_landmark_rmse": resultado["initial_landmark_metrics"]["rmse"],
        "final_landmark_rmse": resultado["final_landmark_metrics"]["rmse"],
        "initial_observation_rmse": resultado["initial_observation_metrics"]["rmse"],
        "final_observation_rmse": resultado["final_observation_metrics"]["rmse"],
        "relative_rank": resultado["anchoring"]["relative_only"]["rank"],
        "relative_nullity": resultado["anchoring"]["relative_only"]["nullity"],
        "known_rank": resultado["anchoring"]["known_landmarks"]["rank"],
        "known_nullity": resultado["anchoring"]["known_landmarks"]["nullity"],
        "full_rank": resultado["anchoring"]["full"]["rank"],
        "full_nullity": resultado["anchoring"]["full"]["nullity"],
        "jacobian_shape": resultado["final_system"]["jacobian"].shape,
        "hessian_shape": resultado["final_system"]["hessian"].shape,
        "schur_shape": resultado["schur"]["reduced_hessian"].shape,
    }
```

---

### Resultados del grafo creado

#### Conteo de observaciones

| Landmark | Tipo | Observaciones |
|---|---|---:|
| `l0` | conocido y fijo | `3` |
| `l1` | conocido y fijo | `8` |
| `l2` | desconocido y variable | `6` |
| `l3` | desconocido y variable | `10` |
| `l4` | desconocido y variable | `9` |
| `l5` | desconocido y variable | `10` |

Los landmarks desconocidos tienen múltiples observaciones, lo que permite estimar su posición con redundancia.

#### Posiciones de los landmarks

| Landmark | Posición real | Estimación inicial | Estimación final | Se optimiza |
|---|---|---|---|:---:|
| `l0` | `(-3.250000, 2.150000)` | `(-3.250000, 2.150000)` | `(-3.250000, 2.150000)` | no |
| `l1` | `(3.050000, -2.050000)` | `(3.050000, -2.050000)` | `(3.050000, -2.050000)` | no |
| `l2` | `(-3.550000, -1.750000)` | `(-3.339977, -1.731662)` | `(-3.545144, -1.746178)` | sí |
| `l3` | `(-0.850000, 2.350000)` | `(-0.823025, 2.497561)` | `(-0.844448, 2.353498)` | sí |
| `l4` | `(1.350000, -2.200000)` | `(1.402983, -1.897574)` | `(1.351877, -2.194922)` | sí |
| `l5` | `(3.750000, 1.950000)` | `(3.572501, 2.404270)` | `(3.760036, 1.948987)` | sí |

Los landmarks conocidos conservan exactamente su posición.

Los landmarks desconocidos se desplazan desde su inicialización hasta una posición compatible con todas sus observaciones.

#### Coste por tipo de factor

| Tipo de factor | Coste inicial | Coste final |
|---|---:|---:|
| `pose_prior` | `0.000000000000` | `0.016973543522` |
| `odometry` | `0.000000000000` | `0.338377574412` |
| `landmark_observation_known` | `67.236938581359` | `0.215511208521` |
| `landmark_observation_unknown` | `94.051539581699` | `0.665890789453` |

La trayectoria inicial se obtiene integrando exactamente las mediciones de odometría.

Por ello, el coste odométrico inicial es prácticamente cero.

La inconsistencia inicial aparece principalmente en las observaciones de landmarks.

La optimización permite pequeños residuos de odometría para reducir de manera global los errores pose-landmark.

#### Métricas antes y después

| Métrica | Inicial | Final |
|---|---:|---:|
| Coste total | `161.288478163` | `1.236753116` |
| RMSE de posición de poses | `0.220038504 m` | `0.011611172 m` |
| RMSE angular | `2.207686093°` | `0.109460483°` |
| RMSE de landmarks desconocidos | `0.315865259 m` | `0.007285562 m` |
| RMSE de observaciones | `0.198609042 m` | `0.014681971 m` |

```text
reducción del coste:
99.233204 %

reducción del RMSE de poses:
94.723118 %

reducción del RMSE de landmarks:
97.693459 %

reducción del RMSE de observaciones:
92.607602 %
```

#### Evolución de la optimización

| Iteración | Coste antes | Coste después | RMSE poses | RMSE landmarks | RMSE observaciones | $\lambda$ | $\lVert\Delta Y\rVert$ | Aceptada |
|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `1` | `161.288478163057` | `1.508683968452` | `0.016637877 m` | `0.016534681 m` | `0.016841023 m` | `0.001` | `1.02357222135` | `sí` |
| `2` | `1.508683968452` | `1.236754613418` | `0.011623186 m` | `0.007307279 m` | `0.014681279 m` | `0.00032` | `0.0369515579476` | `sí` |
| `3` | `1.236754613418` | `1.236753115926` | `0.011611208 m` | `0.007285616 m` | `0.014681970 m` | `0.0001024` | `0.000114021822744` | `sí` |
| `4` | `1.236753115926` | `1.236753115909` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` | `3.2768e-05` | `3.27368798014e-07` | `sí` |
| `5` | `1.236753115909` | `1.236753115909` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` | `1.048576e-05` | `1.17991223576e-09` | `sí` |

La primera iteración produce la corrección principal.

Las iteraciones posteriores refinan poses y landmarks hasta que la norma del incremento es prácticamente nula.

#### Anclaje y libertad de gauge

| Sistema | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Solo restricciones relativas | `(109, 50)` | `47` | `3` |
| Con landmarks conocidos | `(131, 50)` | `50` | `0` |
| Sistema completo | `(134, 50)` | `50` | `0` |

Sin prior y sin observaciones hacia landmarks conocidos quedan tres libertades globales:

```text
traslación en x

traslación en y

rotación
```

Las observaciones hacia `l0` y `l1` eliminan esa libertad porque ambos landmarks poseen posiciones globales fijas.

#### Dimensiones del sistema

```text
variables de poses:
14 × 3 = 42

variables de landmarks desconocidos:
4 × 2 = 8

estado completo:
50

filas de prior:
3

filas de odometría:
13 × 3 = 39

filas de observaciones:
46 × 2 = 92

filas totales:
134
```

Por tanto:

$$
J\in\mathbb{R}^{134\times50}
$$

$$
H\in\mathbb{R}^{50\times50}
$$

#### Complemento de Schur

La partición utilizada es:

$$
H=
\begin{bmatrix}
H_{pp}&H_{pl}\\
H_{lp}&H_{ll}
\end{bmatrix}
$$

La Hessiana reducida sobre poses es:

$$
H_{\mathrm{red}}
=
H_{pp}
-
H_{pl}H_{ll}^{-1}H_{lp}
$$

Sus dimensiones son:

```text
H completa:
50 × 50

bloque de poses:
42 × 42

bloque de landmarks:
8 × 8

H reducida:
42 × 42
```

El complemento de Schur muestra cómo los landmarks pueden eliminarse temporalmente del sistema lineal sin perder su efecto sobre las poses.

#### Resumen de la validación

| Magnitud | Resultado |
|---|---:|
| Poses | `14` |
| Landmarks | `6` |
| Landmarks conocidos | `2` |
| Landmarks desconocidos | `4` |
| Odometrías | `13` |
| Observaciones | `46` |
| Factores totales | `60` |
| Dimensión del estado | `50` |
| Estados didácticos | `71` |
| Iteraciones | `5` |
| Convergencia | `sí` |
| Forma de J | `(134, 50)` |
| Forma de H | `(50, 50)` |
| Forma de Schur | `(42, 42)` |

La idea central del código es:

```text
la odometría crea una trayectoria inicial con deriva

las observaciones conectan poses y landmarks

los landmarks conocidos fijan referencias globales

los landmarks desconocidos amplían el estado

la optimización mueve poses y landmarks variables

los landmarks conocidos permanecen inmóviles

el complemento de Schur reduce el sistema sobre poses
```

---

### 6.4.46. Resultado visual

![Landmarks en SLAM: geometría real, estimación inicial y resultado optimizado](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/06_graph_slam/04_landmarks_slam.png)

La figura resume el experimento en tres paneles.

#### Panel izquierdo: geometría real

Muestra:

- la trayectoria real;
- las catorce poses;
- las orientaciones del robot;
- los seis landmarks;
- las líneas de observación válidas;
- la diferencia entre landmarks conocidos y desconocidos.

Las líneas pose-landmark solo aparecen cuando la referencia está dentro del campo de visión y del alcance del sensor.

#### Panel central: estimación inicial

Muestra:

- la trayectoria obtenida por odometría;
- la deriva acumulada;
- los landmarks conocidos en su posición exacta;
- los landmarks desconocidos inicializados desde las observaciones;
- las inconsistencias entre poses, referencias y mediciones.

Los landmarks `l0` y `l1` ya actúan como referencias globales.

Los landmarks `l2`, `l3`, `l4` y `l5` comienzan desplazados.

#### Panel derecho: resultado optimizado

Muestra:

- la trayectoria corregida;
- las poses optimizadas;
- los landmarks desconocidos corregidos;
- los landmarks conocidos sin movimiento;
- las observaciones pose-landmark satisfechas de forma coherente.

La optimización reduce:

```text
RMSE de poses:
0.220039 m
→
0.011611 m

RMSE de landmarks:
0.315865 m
→
0.007286 m

RMSE de observaciones:
0.198609 m
→
0.014682 m
```

La imagen deja claro que:

```text
los landmarks conocidos
permanecen fijos

las poses
se corrigen

los landmarks desconocidos
también se corrigen
```

La gráfica inferior muestra la evolución normalizada del coste y de los errores.

El mayor cambio se produce durante la primera iteración.

---

### 6.4.47. Vídeo o demostración visual

[04_landmarks_slam.webm](https://github.com/user-attachments/assets/892b761a-94d6-4ce1-9662-f10e93900026)

El vídeo graba la demostración completa desde la aparición del entorno hasta el resultado optimizado.

La secuencia comienza presentando:

```text
poses = estados del robot

landmarks = referencias del entorno

observaciones = aristas pose-landmark
```

Después aparecen los seis landmarks.

Se distinguen:

```text
l0 y l1:
conocidos y fijos

l2, l3, l4 y l5:
desconocidos y variables
```

El robot avanza pose a pose.

En cada posición se muestra:

- su orientación;
- el campo de visión;
- el alcance;
- los landmarks visibles;
- las nuevas líneas de observación;
- el identificador de cada referencia.

La trayectoria odométrica acumula deriva mientras se incorporan las trece mediciones consecutivas.

Cuando aparece un landmark conocido, la observación relaciona la pose con una posición global fija.

Cuando aparece por primera vez un landmark desconocido, se crea una estimación inicial.

Las observaciones posteriores refinan esa estimación.

El vídeo muestra progresivamente una estructura como:

```text
x2 ─ l2

x3 ─ l2

x4 ─ l2
```

Esto deja claro que un mismo landmark conecta varias poses.

Después se presenta el grafo completo:

```text
14 poses

6 landmarks

13 odometrías

46 observaciones

1 prior
```

Comienza la optimización conjunta.

En cada iteración se muestran:

```text
coste total

RMSE de poses

RMSE de landmarks

RMSE de observaciones

damping

norma del incremento

aceptación del paso
```

La evolución principal es:

| Iteración | Coste | RMSE poses | RMSE landmarks | RMSE observaciones |
|---:|---:|---:|---:|---:|
| `0` | `161.288478163` | `0.220038504 m` | `0.315865259 m` | `0.198609042 m` |
| `1` | `1.508683968` | `0.016637877 m` | `0.016534681 m` | `0.016841023 m` |
| `2` | `1.236754613` | `0.011623186 m` | `0.007307279 m` | `0.014681279 m` |
| `3` | `1.236753116` | `0.011611208 m` | `0.007285616 m` | `0.014681970 m` |
| `4` | `1.236753116` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` |
| `5` | `1.236753116` | `0.011611172 m` | `0.007285562 m` | `0.014681971 m` |

Durante la primera iteración se observa un movimiento apreciable de la trayectoria y de los landmarks desconocidos.

Los landmarks conocidos permanecen inmóviles durante toda la animación.

Las iteraciones restantes refinan la solución hasta alcanzar:

```text
coste:
1.236753

RMSE de poses:
0.011611 m

RMSE de landmarks:
0.007286 m

RMSE de observaciones:
0.014682 m
```

El vídeo termina mostrando simultáneamente:

```text
trayectoria real

trayectoria inicial

trayectoria optimizada

landmarks reales

landmarks iniciales

landmarks optimizados

landmarks conocidos fijos

líneas de observación

curvas de convergencia
```

El mensaje final es:

```text
las observaciones conectan
trayectoria y mapa

los landmarks conocidos
aportan anclaje global

los landmarks desconocidos
se estiman junto con las poses

la optimización conjunta
reduce la deriva y mejora el mapa
```

---

### 6.4.48. Resumen rápido

- Un landmark es una referencia estable del entorno.
- Puede ser puntual, geométrico, visual o semántico.
- Un landmark puede ser conocido.
- También puede ser una variable desconocida.
- Las poses y landmarks forman tipos distintos de nodos.
- Las observaciones crean aristas pose-landmark.
- El grafo de observaciones es bipartito.
- La medición depende del sensor.
- Puede medirse posición relativa.
- Puede medirse rango.
- Puede medirse rumbo.
- Puede medirse rango y rumbo.
- Una cámara mide normalmente píxeles.
- La función de medición predice la observación.
- El residuo compara medida y predicción.
- La covarianza representa incertidumbre.
- La información pondera el factor.
- Un landmark conocido restringe la pose.
- Un landmark desconocido amplía el estado.
- Un landmark parcialmente conocido admite un prior.
- Una observación monocular no determina profundidad.
- La triangulación utiliza varias vistas.
- La línea base condiciona la profundidad.
- La profundidad inversa ayuda con puntos lejanos.
- Un landmark observado una vez es débil.
- Varias observaciones crean redundancia.
- Un landmark compartido conecta poses.
- Puede actuar como cierre indirecto.
- La asociación de datos es esencial.
- Una asociación incorrecta produce un outlier.
- El detector localiza características.
- El descriptor ayuda a identificarlas.
- OpenCV puede participar en detección y geometría.
- AprilTags aportan identidad explícita.
- Un AprilTag conocido puede anclar el sistema.
- Un AprilTag desconocido puede mapearse.
- Los landmarks visuales pueden ser puntos 3D.
- Los landmarks semánticos representan objetos.
- Los mapas semánticos combinan significado y geometría.
- Los objetos dinámicos no son buenas referencias estáticas.
- Cada factor depende de una pose y un landmark.
- El jacobiano contiene dos bloques por observación.
- La Hessiana conserva estructura dispersa.
- Puede eliminarse temporalmente el bloque de landmarks.
- El complemento de Schur reduce el sistema.
- Sin referencia global existe gauge.
- Un prior o landmark conocido elimina el gauge.
- Los kernels robustos limitan asociaciones incorrectas.
- El front-end detecta y asocia.
- El back-end optimiza poses y mapa.

---

### 6.4.49. Conexiones con otras páginas

| Página o concepto | Relación |
|---|---|
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducci%C3%B3n-a-slam) | Introduce trayectoria, sensores y deriva |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Compara grafos solo de poses con grafos pose-landmark |
| [6.3. Loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#63-loop-closure-o-cierre-de-bucle) | Un landmark compartido puede generar una relación de largo alcance |
| [5.1. Grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Interpreta poses, landmarks y factores |
| [5.2. Mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define la función de observación |
| [5.3. Funciones de coste](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Integra observaciones en el objetivo |
| [5.4. Incertidumbre](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Pondera las mediciones |
| [5.5. Priors](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#55-priors-y-anclaje-del-grafo) | Ancla poses o landmarks conocidos |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#56-optimizaci%C3%B3n-no-lineal) | Ajusta trayectoria y mapa |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#57-jacobianos-y-estructura-dispersa) | Explica los bloques pose-landmark |
| OpenCV | Detección, descripción, asociación y geometría visual |
| AprilTags | Landmarks identificables con pose relativa |
| Detección de características | Genera observaciones visuales |
| Descriptores | Permiten reconocer landmarks |
| Asociación de datos | Relaciona observaciones y variables |
| Triangulación | Inicializa puntos 3D |
| Bundle adjustment | Optimiza poses y landmarks visuales |
| Complemento de Schur | Elimina landmarks del sistema reducido |
| LiDAR | Detecta puntos, líneas, planos y reflectores |
| Mapas semánticos | Añaden clases y objetos al mapa |
| RANSAC | Rechaza correspondencias incorrectas |
| Kernels robustos | Reducen la influencia de outliers |
| Sensor de profundidad | Inicializa landmarks 3D directamente |
| Balizas | Proporcionan referencias identificables |
| GNSS | Puede complementar referencias globales |

---

### 6.4.50. Siguiente lectura recomendada

Después de comprender los landmarks, la continuidad natural es:

```text
sensor
→ detección

detección
→ descriptor

descriptor
→ asociación de datos

asociación
→ factor pose-landmark

factores
→ optimización conjunta

optimización
→ trayectoria y mapa
```

Las siguientes lecturas recomendadas son:

1. **Asociación de datos**  
   Para estudiar cómo se decide qué observación corresponde a cada landmark.

2. **Triangulación y geometría multivista**  
   Para inicializar landmarks visuales 3D.

3. **Bundle adjustment**  
   Para optimizar conjuntamente poses de cámara y puntos 3D.

4. **Complemento de Schur**  
   Para resolver eficientemente sistemas con muchos landmarks.

5. **AprilTags y marcadores fiduciales**  
   Para utilizar referencias con identidad explícita.

6. **OpenCV y detección de características**  
   Para conectar el modelo matemático con imágenes reales.

7. **Mapas semánticos**  
   Para representar objetos y regiones con significado.

8. **Landmarks dinámicos**  
   Para distinguir referencias estáticas de objetos móviles.

> **Idea de continuidad:**  
> Los landmarks permiten que el robot relacione su trayectoria con elementos persistentes del entorno. Cuando la referencia es conocida, aporta anclaje global. Cuando es desconocida, se convierte en una variable del mapa. Las observaciones repetidas conectan poses y landmarks, reducen incertidumbre y permiten estimar conjuntamente dónde está el robot y cómo está organizado el entorno.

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

> **Estado:** apartado preparado para su desarrollo.

Estudiará cómo decidir qué observaciones corresponden al mismo elemento del entorno.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

> **Estado:** apartado preparado para su desarrollo.

Introducirá mecanismos para reducir el efecto de medidas erróneas y asociaciones incorrectas.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

> **Estado:** apartado preparado para su desarrollo.

Tratará la relación y fusión de trayectorias, mapas y restricciones procedentes de varios robots.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

> **Estado:** apartado preparado para su desarrollo.

Recursos prácticos para implementar, visualizar y experimentar con algoritmos y optimización de grafos.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

> **Estado:** apartado preparado para su desarrollo.

Recopilará librerías de Python, ROS2 y herramientas especializadas para grafos y Graph SLAM.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

> **Estado:** apartado preparado para su desarrollo.

Incluirá ejercicios progresivos, figuras, animaciones y comprobaciones de resultados.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)

---

---

---

## ⬅️ Volver a las páginas anteriores

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

También puedes regresar directamente a:

- [Índice de Grafos (4)](#indice-grafos-4)
- [Índice de Grafos (3)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#indice-grafos-3)
- [Índice de Grafos (2)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#indice-grafos-2)
- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)