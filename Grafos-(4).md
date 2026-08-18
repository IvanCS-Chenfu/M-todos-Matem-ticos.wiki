<a id="grafos-4"></a>

# Grafos (4)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **5.5** y reúne el temario hasta el apartado **6.2**.

## ⬅️ Páginas anteriores

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

[Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

## ➡️ Página siguiente

[Ir a la página 5 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

---

<a id="indice-grafos-4"></a>

## 📑 Índice de esta cuarta página

5. **Continuación de Matemáticas para optimización en grafos**
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
   - [5.7. Jacobianos y estructura dispersa](#5-7-jacobianos-y-estructura-dispersa)

6. [Graph SLAM y SLAM basado en grafos](#6-graph-slam-y-slam-basado-en-grafos)
   - [6.1. Introducción a SLAM](#6-1-introduccion-a-slam)
   - [6.2. Pose Graph SLAM](#6-2-pose-graph-slam)

---

<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

En un grafo de restricciones relativas, las aristas indican cómo deben relacionarse unas variables con otras.

Por ejemplo, una medición entre dos poses puede expresar:

$$
z_{ij}\approx x_i^{-1}\oplus x_j
$$

Esta restricción permite conocer la posición de \(x_j\) respecto a \(x_i\), pero no determina por sí sola dónde está situado el conjunto completo respecto al mundo.

```text
las aristas relativas fijan la forma interna del grafo

pero no fijan su posición y orientación globales
```

Si todas las poses se trasladan y giran juntas, las transformaciones relativas pueden permanecer exactamente iguales.

El grafo conserva su geometría interna, pero puede “flotar” sobre el plano.

Para elegir un sistema de referencia se introduce un **prior**, es decir, una restricción absoluta sobre una variable.

```text
sin prior
→ existe libertad global de traslación y rotación

con prior
→ se define el origen y la orientación del mapa
```

En un problema de poses 2D, un prior sobre la primera pose puede escribirse como:

$$
x_0\approx z_0^{\text{prior}}
$$

Su coste es:

$$
F_0(x_0)
=
e_0(x_0)^T
\Omega_0
e_0(x_0)
$$

El coste total del grafo pasa a ser:

$$
F(x)
=
F_0(x_0)
+
\sum_{(i,j)\in E}
e_{ij}(x)^T
\Omega_{ij}
e_{ij}(x)
$$

```mermaid
flowchart LR
    W["Sistema de referencia mundial"]
    P["Prior sobre x₀"]
    X0["Pose x₀"]
    X1["Pose x₁"]
    X2["Pose x₂"]
    R1["Restricción relativa z₀₁"]
    R2["Restricción relativa z₁₂"]
    M["Mapa anclado"]

    W --> P
    P --> X0
    X0 --> R1
    R1 --> X1
    X1 --> R2
    R2 --> X2
    X2 --> M

    click R1 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones"
    click P "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo"
    click M "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam"
```

---

### 5.5.1. Idea central

Un grafo formado exclusivamente por restricciones relativas puede determinar:

- distancias relativas;
- orientaciones relativas;
- forma de la trayectoria;
- coherencia interna;
- cierres de ciclo.

Sin embargo, no puede determinar de manera única:

- el origen global;
- la orientación global;
- la posición absoluta de la trayectoria.

La solución no es un único conjunto de poses, sino una familia de soluciones equivalentes.

---

### 5.5.2. Ejemplo intuitivo

Supongamos tres poses en línea:

```text
x₀ ── 1 m ── x₁ ── 1 m ── x₂
```

Una posible solución es:

```text
x₀ = (0, 0)
x₁ = (1, 0)
x₂ = (2, 0)
```

Otra solución igualmente válida es:

```text
x₀ = (10, 5)
x₁ = (11, 5)
x₂ = (12, 5)
```

Las diferencias relativas siguen siendo:

```text
x₁ - x₀ = 1 m
x₂ - x₁ = 1 m
```

El coste relativo no cambia.

---

### 5.5.3. Traslación global

Si todas las posiciones se trasladan mediante el mismo vector \(t\):

$$
p_i'=p_i+t
$$

entonces:

$$
p_j'-p_i'
=
(p_j+t)-(p_i+t)
$$

y:

$$
p_j'-p_i'=p_j-p_i
$$

Las restricciones relativas no pueden observar esa traslación común.

En dos dimensiones existen dos grados de libertad de traslación:

```text
traslación global en x
traslación global en y
```

---

### 5.5.4. Rotación global

En un grafo de poses 2D, también puede aplicarse una rotación global.

Si:

$$
x_i'=g\oplus x_i
$$

para una transformación global fija \(g\), entonces:

$$
(x_i')^{-1}\oplus x_j'
$$

mantiene la misma relación relativa que:

$$
x_i^{-1}\oplus x_j
$$

Por tanto, el grafo completo puede girarse sin cambiar sus mediciones relativas.

---

### 5.5.5. Libertad de gauge

La libertad global que no puede observarse recibe el nombre de **libertad de gauge**.

En un pose graph conectado de \(SE(2)\), normalmente existen tres grados de libertad de gauge:

```text
traslación global en x
traslación global en y
rotación global
```

En \(SE(3)\) aparecen seis:

```text
tres traslaciones
tres rotaciones
```

El término *gauge* indica que varias representaciones describen la misma geometría física relativa.

---

### 5.5.6. Soluciones equivalentes

Sea una solución:

$$
X=
\{x_0,x_1,\ldots,x_n\}
$$

Si se aplica la misma transformación global \(g\) a todas las poses:

$$
X'=
\{g\oplus x_0,g\oplus x_1,\ldots,g\oplus x_n\}
$$

entonces, para restricciones puramente relativas:

$$
F(X')=F(X)
$$

Ambos conjuntos pertenecen a la misma clase de equivalencia.

El optimizador no puede elegir uno de ellos sin información adicional.

---

### 5.5.7. El grafo puede conservar su forma

La ausencia de prior no significa que el grafo carezca de estructura.

Puede estar perfectamente determinada su geometría interna.

```text
distancias relativas:
determinadas

ángulos relativos:
determinados

posición global:
indeterminada

orientación global:
indeterminada
```

Esto distingue un problema de gauge de un problema con pocas restricciones internas.

---

### 5.5.8. Grafo flotante

Se dice que el grafo “flota” porque puede trasladarse o girarse como un bloque rígido.

La expresión es visualmente útil:

```text
las aristas mantienen unidos los nodos

pero nada une el conjunto al mundo
```

Una animación puede mostrar varias copias del mismo grafo en posiciones diferentes, todas con el mismo coste.

---

### 5.5.9. Qué es un prior

Un prior es una restricción que expresa conocimiento previo sobre una variable.

Para una pose:

$$
x_i\approx z_i^{\text{prior}}
$$

Puede representar:

- el origen elegido para el mapa;
- una pose conocida;
- una observación GPS;
- un landmark con posición conocida;
- una calibración previa;
- una condición inicial;
- una referencia externa.

En un factor graph, suele representarse mediante un factor unario.

---

### 5.5.10. Factor unario

Una restricción relativa conecta dos variables:

```text
xᵢ ── factor binario ── xⱼ
```

Un prior afecta a una sola:

```text
prior ── x₀
```

Por ello se denomina factor unario.

Su función de error depende únicamente de la variable anclada:

$$
e_0=e_0(x_0)
$$

---

### 5.5.11. Prior sobre una pose 2D

Para una pose:

$$
x_0=
\begin{bmatrix}
p_x\\
p_y\\
\theta
\end{bmatrix}
$$

un prior puede fijar:

$$
z_0^{\text{prior}}
=
\begin{bmatrix}
p_x^0\\
p_y^0\\
\theta^0
\end{bmatrix}
$$

Un caso frecuente es:

$$
z_0^{\text{prior}}
=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

Así, la primera pose define el origen del mapa.

---

### 5.5.12. Residuo del prior

En forma simplificada:

$$
e_0=
x_0-z_0^{\text{prior}}
$$

En una implementación coherente con \(SE(2)\), puede utilizarse:

$$
e_0
=
\operatorname{Log}
\left(
(z_0^{\text{prior}})^{-1}
\oplus x_0
\right)
$$

La función `Log` transforma la diferencia de grupo en un vector del espacio tangente.

---

### 5.5.13. Coste del prior

El término de coste es:

$$
F_0
=
e_0^T
\Omega_0
e_0
$$

donde:

$$
\Omega_0=\Sigma_0^{-1}
$$

Una información grande obliga a que la pose quede muy cerca del valor prior.

Una información pequeña permite que el resto de las restricciones la desplace.

---

### 5.5.14. Prior duro

Un prior duro fija una variable exactamente.

Conceptualmente:

```text
x₀ no se optimiza
x₀ permanece constante
```

Puede implementarse:

- eliminando sus grados de libertad del sistema;
- marcando la variable como fija;
- imponiendo una restricción exacta.

Ventajas:

- elimina directamente el gauge;
- reduce el número de incógnitas;
- evita elegir una covarianza artificial.

---

### 5.5.15. Prior blando

Un prior blando permite modificar la variable, pero penaliza su separación respecto al valor conocido.

Se expresa mediante una covarianza finita:

$$
\Sigma_0
$$

y una información:

$$
\Omega_0=\Sigma_0^{-1}
$$

Ventajas:

- representa conocimiento absoluto incierto;
- permite fusionar GPS, balizas o landmarks conocidos;
- evita tratar como exacta una referencia ruidosa.

---

### 5.5.16. Diferencia entre fijar y medir

Debe distinguirse:

```text
pose fijada:
no forma parte de las variables libres

pose con prior:
sigue siendo una variable,
pero recibe un coste absoluto
```

Ambas estrategias eliminan el gauge si restringen suficientemente los grados de libertad globales.

No obstante, su interpretación probabilística y numérica es diferente.

---

### 5.5.17. Prior e inicialización no son lo mismo

Una estimación inicial es el punto desde el que comienza un método iterativo.

Un prior es una restricción que permanece en la función de coste.

```text
inicialización:
indica dónde empieza el optimizador

prior:
indica qué soluciones deben ser penalizadas
```

Asignar inicialmente:

```text
x₀ = (0,0,0)
```

no ancla el grafo si después \(x_0\) sigue siendo completamente libre y no existe un factor absoluto.

---

### 5.5.18. Origen del mapa

En muchos sistemas se elige:

$$
x_0=(0,0,0)
$$

Esto no significa necesariamente que el robot se encuentre en el origen de un sistema geográfico real.

Significa que:

```text
el mapa local adopta la primera pose
como origen y orientación de referencia
```

Todas las demás poses se interpretan respecto a ese marco.

---

### 5.5.19. Sistema local y sistema global

Un mapa puede ser coherente en un sistema local sin estar georreferenciado.

#### Sistema local

```text
origen elegido arbitrariamente
orientación definida por la primera pose
```

#### Sistema global

```text
coordenadas conocidas respecto al mundo
por ejemplo UTM, GPS o una instalación
```

Un prior local fija el gauge.

Un prior global también relaciona el mapa con una referencia física externa.

---

### 5.5.20. Landmark conocido

Un landmark con posición absoluta conocida puede anclar el grafo.

Supongamos:

$$
l_k=l_k^{\text{mundo}}
$$

Si el robot observa ese landmark mediante una restricción:

$$
z_{ik}\approx h(x_i,l_k)
$$

la posición conocida de \(l_k\) transmite información absoluta a la pose \(x_i\).

Después, las restricciones relativas propagan esa referencia al resto del grafo.

---

### 5.5.21. Un landmark puede no fijar toda la orientación

El efecto de un landmark depende del modelo de observación.

Por ejemplo, una única distancia a un punto conocido puede restringir la posición a una circunferencia, pero no determinar una pose completa.

Una observación de rumbo y distancia aporta más información.

Por tanto, para eliminar todo el gauge debe comprobarse qué grados de libertad observa realmente la restricción absoluta.

---

### 5.5.22. GPS como prior

Una medición GPS puede proporcionar una restricción absoluta sobre la posición:

$$
e_i^{\text{GPS}}
=
p_i-z_i^{\text{GPS}}
$$

Normalmente no fija directamente la orientación.

En \(SE(2)\), si solo se añade una posición GPS aislada, puede quedar libertad de rotación global alrededor de ese punto.

Varias observaciones GPS en poses diferentes pueden contribuir a determinar también la orientación de la trayectoria.

---

### 5.5.23. Brújula o rumbo absoluto

Una brújula puede proporcionar un prior angular:

$$
e_i^\theta
=
\operatorname{wrap}
(\theta_i-z_i^\theta)
$$

Este factor restringe la orientación global, pero no la traslación.

La combinación:

```text
posición absoluta
+
rumbo absoluto
```

puede anclar completamente una pose 2D.

---

### 5.5.24. Prior parcial

Un prior no tiene por qué restringir todas las componentes.

Puede afectar solo a:

- \(x\);
- \(y\);
- \(\theta\);
- una combinación de ellas.

Una matriz de información diagonal puede reflejarlo:

$$
\Omega_0=
\begin{bmatrix}
\omega_x & 0 & 0\\
0 & \omega_y & 0\\
0 & 0 & \omega_\theta
\end{bmatrix}
$$

Un peso nulo representa una dirección no restringida en el modelo idealizado.

---

### 5.5.25. Prior completo en \(SE(2)\)

Para eliminar los tres grados de libertad globales de un grafo 2D conectado, puede utilizarse un prior completo sobre una pose:

$$
\Omega_0\succ0
$$

Esto significa que la información es definida positiva y penaliza:

```text
traslación en x
traslación en y
orientación
```

La solución queda expresada en el marco definido por ese prior.

---

### 5.5.26. Componentes desconectadas

Si el grafo tiene varias componentes conectadas, un único prior solo ancla la componente que contiene la variable priorizada.

```text
componente A con prior:
anclada

componente B sin conexión:
continúa flotando
```

Cada componente independiente necesita suficiente información absoluta para eliminar su propio gauge.

---

### 5.5.27. Cierre de ciclo no sustituye al prior

Un cierre de ciclo mejora la consistencia interna:

```text
x₀ → x₁ → x₂ → x₃ → x₀
```

Puede corregir deriva y deformaciones relativas.

Sin embargo, todas las poses del ciclo todavía pueden trasladarse y girarse juntas.

Por tanto:

```text
cierre de ciclo
≠
referencia absoluta
```

---

### 5.5.28. Prior y cierre de ciclo cumplen funciones diferentes

#### Prior

- fija el sistema de referencia;
- elimina el gauge;
- aporta información absoluta.

#### Cierre de ciclo

- conecta zonas visitadas en momentos diferentes;
- corrige deriva;
- aumenta la rigidez interna;
- reduce inconsistencias relativas.

Ambos factores son complementarios.

---

### 5.5.29. Efecto sobre la función de coste

Sin prior:

$$
F_{\text{rel}}(X)
=
\sum_{(i,j)\in E}
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Con prior:

$$
F_{\text{anclado}}(X)
=
e_0^T\Omega_0e_0
+
F_{\text{rel}}(X)
$$

La primera función es invariante ante una transformación global común.

La segunda deja de serlo porque el prior está expresado en un marco fijo.

---

### 5.5.30. Visualización de la invariancia

Una demostración didáctica puede construir varias configuraciones:

```text
configuración A:
grafo en el origen

configuración B:
mismo grafo trasladado

configuración C:
mismo grafo trasladado y girado
```

Sin prior:

$$
F_{\text{rel}}(A)
=
F_{\text{rel}}(B)
=
F_{\text{rel}}(C)
$$

Con prior:

```text
solo la configuración compatible
con la referencia absoluta
mantiene el coste mínimo
```

---

### 5.5.31. Jacobiano y direcciones no observables

Al linealizar los residuos:

$$
e(X+\Delta X)
\approx
e(X)+J\Delta X
$$

las transformaciones globales infinitesimales producen direcciones de \(\Delta X\) que no modifican los residuos relativos.

Estas direcciones pertenecen al espacio nulo del jacobiano:

$$
Jv=0
$$

Representan los grados de libertad no observables.

---

### 5.5.32. Hessiana singular

En mínimos cuadrados:

$$
H\approx J^T\Omega J
$$

Si existe un vector no nulo \(v\) tal que:

$$
Jv=0
$$

entonces:

$$
Hv=0
$$

Por tanto, \(H\) tiene un espacio nulo y no es invertible.

Esto explica algebraicamente por qué el problema sin anclaje no tiene una solución única.

---

### 5.5.33. Sistema normal sin anclar

La actualización suele obtenerse mediante:

$$
H\Delta X=-g
$$

Si \(H\) es singular:

- puede no existir una solución única;
- un solucionador directo puede fallar;
- pueden aparecer advertencias numéricas;
- la actualización puede depender de regularizaciones implícitas;
- el resultado global puede variar arbitrariamente.

El problema no se resuelve simplemente aumentando el número de iteraciones.

---

### 5.5.34. Efecto del prior sobre la Hessiana

El prior añade información a las filas y columnas asociadas a la variable anclada.

Conceptualmente:

$$
H_{\text{total}}
=
H_{\text{relativo}}
+
H_{\text{prior}}
$$

Si el anclaje elimina todas las direcciones de gauge, la matriz puede adquirir rango completo.

Entonces el sistema tiene una solución local única respecto al marco elegido.

---

### 5.5.35. Anclaje mediante eliminación de variables

Si \(x_0\) se fija exactamente, sus componentes no necesitan aparecer como incógnitas.

El vector de actualización puede ser:

$$
\Delta X=
\begin{bmatrix}
\Delta x_1\\
\Delta x_2\\
\vdots\\
\Delta x_n
\end{bmatrix}
$$

en lugar de incluir \(\Delta x_0\).

Las restricciones conectadas a \(x_0\) siguen afectando al sistema, pero su valor se considera conocido.

---

### 5.5.36. Anclaje mediante un prior muy fuerte

Otra estrategia es usar una covarianza muy pequeña:

$$
\Sigma_0=\varepsilon I
$$

con \(\varepsilon\) pequeño.

Entonces:

$$
\Omega_0=
\frac{1}{\varepsilon}I
$$

El resultado se aproxima a una variable fija.

Sin embargo, pesos excesivamente grandes pueden producir problemas de escala y condicionamiento numérico.

---

### 5.5.37. No usar información infinita

En una implementación numérica no debe utilizarse literalmente:

$$
\Omega=\infty
$$

Las alternativas razonables son:

- fijar la variable;
- eliminar sus grados de libertad;
- usar una información finita coherente;
- reformular el sistema.

Un valor enorme elegido arbitrariamente puede dominar las demás restricciones y empeorar el condicionamiento.

---

### 5.5.38. Priors incoherentes

Dos priors pueden contradecirse.

Por ejemplo:

```text
prior A:
x₀ ≈ (0,0,0)

prior B:
x₀ ≈ (5,0,0)
```

Si ambos tienen gran información, el problema intenta encontrar un compromiso con coste alto.

Los priors no son órdenes mágicas independientes del modelo; también son mediciones y pueden contener errores.

---

### 5.5.39. Varios priors compatibles

Varios priors pueden ser útiles cuando representan observaciones absolutas reales:

- GPS en distintos instantes;
- balizas conocidas;
- landmarks cartografiados;
- orientación magnética;
- restricciones de altura.

La función total incluye todos sus términos:

$$
F(X)
=
\sum_{k\in P}
e_k^{\text{prior}\,T}
\Omega_k^{\text{prior}}
e_k^{\text{prior}}
+
\sum_{(i,j)\in E}
e_{ij}^T\Omega_{ij}e_{ij}
$$

---

### 5.5.40. Prior mínimo para elegir coordenadas

Cuando el objetivo es únicamente eliminar el gauge, basta elegir una referencia.

En un grafo 2D conectado puede fijarse completamente una pose:

```text
x₀ = (0,0,0)
```

Este prior no afirma necesariamente que exista un sensor absoluto.

Puede ser simplemente una convención de coordenadas.

---

### 5.5.41. Prior físico y prior de gauge

Conviene distinguir dos usos.

#### Prior de gauge

```text
elige una representación
entre soluciones equivalentes
```

Ejemplo:

```text
fijar la primera pose en el origen
```

#### Prior físico

```text
incorpora una observación absoluta real
con incertidumbre
```

Ejemplo:

```text
GPS, baliza o landmark conocido
```

El primer tipo define coordenadas.

El segundo añade información sobre el mundo.

---

### 5.5.42. Anclaje y marginalización

En sistemas incrementales pueden eliminarse variables antiguas mediante marginalización.

La información eliminada se resume en un nuevo factor prior sobre las variables restantes.

Por tanto, un prior también puede representar:

```text
información acumulada
procedente de variables que ya no están explícitas
```

Este prior suele ser denso y puede introducir correlaciones.

---

### 5.5.43. Errores comunes

#### Confundir prior con estimación inicial

Empezar en el origen no fija la variable.

#### Pensar que un cierre de ciclo elimina el gauge

Solo mejora la estructura relativa.

#### Fijar una pose y añadir además un prior contradictorio

Puede duplicar o distorsionar la restricción.

#### Usar un peso arbitrariamente enorme

Puede empeorar el condicionamiento.

#### Anclar una componente y olvidar otra desconectada

La segunda seguirá siendo singular.

#### Suponer que cualquier landmark fija una pose completa

Depende del modelo de observación.

#### Ignorar la incertidumbre de una referencia absoluta

GPS y balizas también tienen ruido.

#### Confundir mapa local con mapa global

Un mapa anclado en \(x_0\) puede seguir sin estar georreferenciado.

#### Eliminar demasiados grados de libertad

Puede imponerse una geometría absoluta que los sensores no justifican.

#### Interpretar el gauge como error físico

Las soluciones relacionadas por una transformación global pueden describir exactamente la misma situación relativa.

---

### 5.5.44. Preguntas de comprobación

1. ¿Por qué un grafo de restricciones relativas puede flotar?
2. ¿Qué transformaciones globales permanecen sin observar en \(SE(2)\)?
3. ¿Cuántos grados de libertad de gauge existen normalmente en \(SE(3)\)?
4. ¿Qué significa que dos soluciones sean equivalentes?
5. ¿Qué es un prior?
6. ¿Por qué se representa como un factor unario?
7. ¿Qué diferencia existe entre un prior y una restricción relativa?
8. ¿Qué diferencia existe entre un prior y una inicialización?
9. ¿Qué diferencia existe entre fijar una variable y añadir un prior blando?
10. ¿Qué representa la covarianza del prior?
11. ¿Qué ocurre al aumentar la información del prior?
12. ¿Por qué un cierre de ciclo no fija el sistema global?
13. ¿Cómo puede un landmark conocido anclar un grafo?
14. ¿Una única distancia a un landmark determina una pose completa?
15. ¿Qué componentes puede restringir un GPS?
16. ¿Cómo puede restringirse la orientación absoluta?
17. ¿Qué sucede en un grafo con componentes desconectadas?
18. ¿Qué significa \(Jv=0\)?
19. ¿Por qué la Hessiana puede ser singular?
20. ¿Cómo cambia la Hessiana al añadir un prior?
21. ¿Cómo puede eliminarse una pose fija del vector de incógnitas?
22. ¿Por qué no conviene utilizar información infinita?
23. ¿Qué ocurre cuando dos priors son incompatibles?
24. ¿Qué diferencia existe entre un prior de gauge y un prior físico?
25. ¿Por qué la marginalización puede producir un prior?
26. ¿Qué significa elegir la primera pose como origen?
27. ¿Un mapa local anclado está necesariamente georreferenciado?
28. ¿Qué debe comprobarse antes de afirmar que el gauge se ha eliminado?
29. ¿Cómo se reconoce numéricamente un sistema no anclado?
30. ¿Cómo se conecta este apartado con Pose Graph SLAM?

---

### 5.5.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `05_prior_anclaje_grafo.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/05_prior_anclaje_grafo.py)

El ejemplo construye un pose graph de cuatro poses en $SE(2)$ y compara:

```text
un grafo formado solo por restricciones relativas

el mismo grafo con un prior sobre la primera pose
```

También genera tres configuraciones globales:

```text
A:
configuración original

B:
configuración trasladada

C:
configuración rotada y trasladada
```

Las tres conservan la misma geometría interna y el mismo coste relativo. El prior rompe esa equivalencia y selecciona la configuración compatible con el sistema de referencia mundial.

Los datos deterministas son:

```python
    "x1": np.array([2.0, 0.35, np.deg2rad(12.0)], dtype=float),
    "x2": np.array([3.75, 1.55, np.deg2rad(36.0)], dtype=float),
    "x3": np.array([2.25, 3.10, np.deg2rad(82.0)], dtype=float),
}

ARISTAS_RELATIVAS = [
    ("x0", "x1", "odometría"),
    ("x1", "x2", "odometría"),
    ("x2", "x3", "odometría"),
    ("x3", "x0", "cierre de ciclo"),
]

SIGMAS_RELATIVAS = np.array(
    [0.18, 0.18, np.deg2rad(4.0)],
    dtype=float,
)

RUIDO_CIERRE = np.array(
    [0.08, -0.05, np.deg2rad(2.0)],
    dtype=float,
)

POSE_PRIOR = np.array([0.0, 0.0, 0.0], dtype=float)
SIGMAS_PRIOR = np.array(
    [0.10, 0.10, np.deg2rad(2.0)],
    dtype=float,
)

TRANSFORMACION_TRASLADADA = np.array(
    [3.40, 1.45, 0.0],
    dtype=float,
)

TRANSFORMACION_ROTADA = np.array(
    [-1.20, 2.35, np.deg2rad(35.0)],
    dtype=float,
)


```

Las poses base son:

| Pose | Posición $x$ | Posición $y$ | Orientación |
|---|---:|---:|---:|
| `x0` | `0.000 m` | `0.000 m` | `0.000°` |
| `x1` | `2.000 m` | `0.350 m` | `12.000°` |
| `x2` | `3.750 m` | `1.550 m` | `36.000°` |
| `x3` | `2.250 m` | `3.100 m` | `82.000°` |

Las restricciones son:

```text
x0 → x1:
odometría

x1 → x2:
odometría

x2 → x3:
odometría

x3 → x0:
cierre de ciclo
```

El cierre de ciclo incorpora un pequeño error determinista:

$$
\delta z_{30}
=
\begin{bmatrix}
0.08\\
-0.05\\
2^\circ
\end{bmatrix}
$$

Esto permite obtener un coste relativo pequeño, pero distinto de cero.

---

#### Normalización angular

```python
def normalizar_angulo(angulo):
    """Normaliza un ángulo al intervalo [-pi, pi)."""

    angulo = float(angulo)
    if not np.isfinite(angulo):
        raise ValueError("El ángulo debe ser finito.")

    return float((angulo + np.pi) % (2.0 * np.pi) - np.pi)
```

La orientación se normaliza al intervalo:

$$
[-\pi,\pi)
$$

Así, dos orientaciones equivalentes no generan residuos artificialmente grandes por atravesar el límite de $\pm\pi$.

---

#### Validación de poses

```python
def validar_pose(pose, nombre="pose"):
    """Valida una pose SE(2) representada por (x, y, theta)."""

    pose = np.asarray(pose, dtype=float)

    if pose.shape != (3,):
        raise ValueError(f"{nombre} debe contener (x, y, theta).")
    if not np.all(np.isfinite(pose)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    pose = pose.copy()
    pose[2] = normalizar_angulo(pose[2])
    return pose
```

Cada pose debe contener exactamente:

```text
x
y
theta
```

La función comprueba las dimensiones, rechaza valores no finitos y normaliza la orientación.

---

#### Conversión entre poses y matrices homogéneas

```python
def pose_a_matriz_se2(pose):
    """Convierte una pose (x, y, theta) en una matriz homogénea 3x3."""

    x, y, theta = validar_pose(pose)
    coseno = np.cos(theta)
    seno = np.sin(theta)

    return np.array(
        [
            [coseno, -seno, x],
            [seno, coseno, y],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
```

```python
def matriz_a_pose_se2(matriz):
    """Convierte una matriz homogénea 3x3 en una pose SE(2)."""

    matriz = np.asarray(matriz, dtype=float)

    if matriz.shape != (3, 3):
        raise ValueError("La transformación debe ser una matriz 3x3.")
    if not np.all(np.isfinite(matriz)):
        raise ValueError("La transformación debe contener valores finitos.")
    if not np.allclose(matriz[2], [0.0, 0.0, 1.0], atol=1e-12):
        raise ValueError("La última fila de una transformación SE(2) no es válida.")

    theta = np.arctan2(matriz[1, 0], matriz[0, 0])
    return np.array(
        [matriz[0, 2], matriz[1, 2], normalizar_angulo(theta)],
        dtype=float,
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
\cos\theta & -\sin\theta & p_x\\
\sin\theta & \cos\theta & p_y\\
0 & 0 & 1
\end{bmatrix}
$$

La representación homogénea permite componer e invertir transformaciones con operaciones matriciales.

---

#### Composición e inversión en $SE(2)$

```python
def componer_poses_se2(pose_a, pose_b):
    """Calcula pose_a ⊕ pose_b mediante matrices homogéneas."""

    return matriz_a_pose_se2(
        pose_a_matriz_se2(pose_a) @ pose_a_matriz_se2(pose_b)
    )
```

```python
def invertir_pose_se2(pose):
    """Calcula la transformación inversa de una pose SE(2)."""

    matriz = pose_a_matriz_se2(pose)
    rotacion = matriz[:2, :2]
    traslacion = matriz[:2, 2]

    inversa = np.eye(3, dtype=float)
    inversa[:2, :2] = rotacion.T
    inversa[:2, 2] = -rotacion.T @ traslacion
    return matriz_a_pose_se2(inversa)
```

La composición se calcula mediante:

$$
T(x_a\oplus x_b)=T(x_a)T(x_b)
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
T^{-1}=
\begin{bmatrix}
R^T&-R^Tt\\
0&1
\end{bmatrix}
$$

---

#### Predicción y residuo relativos

```python
def calcular_prediccion_relativa(pose_i, pose_j):
    """Calcula la pose de x_j expresada en el sistema de x_i."""

    return componer_poses_se2(invertir_pose_se2(pose_i), pose_j)
```

```python
def calcular_residuo_relativo(medicion, prediccion):
    """Calcula el error SE(2): z_ij^-1 ⊕ (x_i^-1 ⊕ x_j)."""

    error = componer_poses_se2(invertir_pose_se2(medicion), prediccion)
    error[2] = normalizar_angulo(error[2])
    return error
```

La predicción de la medición entre dos poses es:

$$
\hat z_{ij}
=
x_i^{-1}\oplus x_j
$$

El residuo utilizado por cada arista es:

$$
e_{ij}
=
z_{ij}^{-1}
\oplus
\left(
x_i^{-1}\oplus x_j
\right)
$$

El vector resultante contiene dos errores de traslación y un error angular.

---

#### Transformación global de todo el grafo

```python
def aplicar_transformacion_global(poses, transformacion_global):
    """Aplica por la izquierda la misma transformación global a todas las poses."""

    transformacion_global = validar_pose(
        transformacion_global,
        "transformación global",
    )

    return {
        nombre: componer_poses_se2(transformacion_global, pose)
        for nombre, pose in poses.items()
    }
```

La misma transformación global $g$ se aplica a todas las poses:

$$
x_i'=g\oplus x_i
$$

Las predicciones relativas permanecen invariantes:

$$
(x_i')^{-1}\oplus x_j'
=
x_i^{-1}\oplus x_j
$$

Por tanto, trasladar o girar todo el grafo no modifica sus restricciones internas.

---

#### Covarianza e información

```python
def crear_covarianza_diagonal(sigmas):
    """Construye una covarianza diagonal a partir de desviaciones estándar."""

    sigmas = np.asarray(sigmas, dtype=float)

    if sigmas.shape != (3,):
        raise ValueError("Se esperaban tres desviaciones estándar.")
    if not np.all(np.isfinite(sigmas)) or np.any(sigmas <= 0.0):
        raise ValueError("Las desviaciones estándar deben ser positivas y finitas.")

    return np.diag(sigmas**2)
```

```python
def calcular_matriz_informacion(covarianza):
    """Calcula la inversa de una covarianza definida positiva."""

    covarianza = np.asarray(covarianza, dtype=float)

    if covarianza.shape != (3, 3):
        raise ValueError("La covarianza debe ser una matriz 3x3.")
    if not np.all(np.isfinite(covarianza)):
        raise ValueError("La covarianza debe contener valores finitos.")
    if not np.allclose(covarianza, covarianza.T, atol=1e-12):
        raise ValueError("La covarianza debe ser simétrica.")
    if np.any(np.linalg.eigvalsh(covarianza) <= 0.0):
        raise ValueError("La covarianza debe ser definida positiva.")

    informacion = np.linalg.inv(covarianza)

    if not np.allclose(
        covarianza @ informacion,
        np.eye(3),
        atol=1e-10,
    ):
        raise ValueError("La información no es la inversa de la covarianza.")

    return informacion
```

Las restricciones relativas utilizan las desviaciones estándar:

```text
sigma_x     = 0.18 m
sigma_y     = 0.18 m
sigma_theta = 4°
```

El prior utiliza:

```text
sigma_x     = 0.10 m
sigma_y     = 0.10 m
sigma_theta = 2°
```

La covarianza diagonal es:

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

La información es:

$$
\Omega=\Sigma^{-1}
$$

Para el prior se obtiene aproximadamente:

$$
\Sigma_0=
\begin{bmatrix}
0.010000000 & 0 & 0\\
0 & 0.010000000 & 0\\
0 & 0 & 0.001218470
\end{bmatrix}
$$

y:

$$
\operatorname{diag}(\Omega_0)
=
\begin{bmatrix}
100.000000\\
100.000000\\
820.701588
\end{bmatrix}
$$

---

#### Coste cuadrático ponderado

```python
def calcular_coste_ponderado(residuo, informacion):
    """Calcula e^T Omega e y evita negativos debidos a redondeo."""

    residuo = validar_pose(residuo, "residuo")
    informacion = np.asarray(informacion, dtype=float)

    if informacion.shape != (3, 3):
        raise ValueError("La información debe ser una matriz 3x3.")
    if not np.all(np.isfinite(informacion)):
        raise ValueError("La información debe contener valores finitos.")

    coste = float(residuo.T @ informacion @ residuo)

    if coste < -1e-10:
        raise ValueError("Un coste cuadrático no puede ser negativo.")

    return max(coste, 0.0)
```

Cada residuo aporta:

$$
F=e^T\Omega e
$$

La función también evita devolver valores negativos diminutos producidos únicamente por errores numéricos.

---

#### Creación de las mediciones relativas

```python
def crear_mediciones_relativas(poses):
    """Crea mediciones relativas deterministas a partir de las poses base."""

    mediciones = {}

    for origen, destino, sensor in ARISTAS_RELATIVAS:
        medicion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )

        if sensor == "cierre de ciclo":
            medicion = componer_poses_se2(medicion, RUIDO_CIERRE)

        mediciones[(origen, destino)] = medicion

    return mediciones
```

Para cada arista se calcula inicialmente:

$$
z_{ij}=x_i^{-1}\oplus x_j
$$

En el cierre de ciclo se compone además el ruido determinista definido al comienzo del script.

---

#### Residuos y coste relativo

```python
def calcular_residuos_relativos(graph, poses):
    """Evalúa todos los residuos de las aristas relativas del pose graph."""

    residuos = {}

    for _, _, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            continue

        origen = datos["origin"]
        destino = datos["target"]
        prediccion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )
        residuos[(origen, destino)] = calcular_residuo_relativo(
            datos["measurement"],
            prediccion,
        )

    return residuos
```

```python
def calcular_coste_relativo(graph, poses):
    """Suma los costes de todas las restricciones relativas."""

    residuos = calcular_residuos_relativos(graph, poses)
    contribuciones = {}

    for arista, residuo in residuos.items():
        informacion = graph.edges[arista]["information"]
        contribuciones[arista] = calcular_coste_ponderado(
            residuo,
            informacion,
        )

    return {
        "residuals": residuos,
        "contributions": contribuciones,
        "cost": float(sum(contribuciones.values())),
    }
```

El coste del grafo formado únicamente por restricciones relativas es:

$$
F_{\mathrm{rel}}(X)
=
\sum_{(i,j)\in E}
e_{ij}^T
\Omega_{ij}
e_{ij}
$$

Las contribuciones calculadas en la configuración base son:

| Arista | Coste |
|---|---:|
| `x0 → x1` | `0.000000000` |
| `x3 → x0` | `0.524691358` |
| `x1 → x2` | `0.000000000` |
| `x2 → x3` | `0.000000000` |
| **Total** | **`0.524691358`** |

Las tres configuraciones globales conservan exactamente este mismo total.

---

#### Residuo y coste del prior

```python
def calcular_residuo_prior(pose, pose_prior):
    """Calcula el residuo absoluto del prior en SE(2)."""

    residuo = componer_poses_se2(
        invertir_pose_se2(pose_prior),
        pose,
    )
    residuo[2] = normalizar_angulo(residuo[2])
    return residuo
```

```python
def calcular_coste_prior(pose, pose_prior, informacion_prior):
    """Calcula el término absoluto e_0^T Omega_0 e_0."""

    residuo = calcular_residuo_prior(pose, pose_prior)
    return {
        "residual": residuo,
        "cost": calcular_coste_ponderado(residuo, informacion_prior),
    }
```

El prior fija:

$$
z_0^{\mathrm{prior}}
=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

Su residuo es:

$$
e_0
=
\left(
z_0^{\mathrm{prior}}
\right)^{-1}
\oplus x_0
$$

y su coste:

$$
F_0=e_0^T\Omega_0e_0
$$

La configuración original satisface exactamente el prior. Las configuraciones desplazadas conservan el coste relativo, pero reciben una penalización absoluta.

---

#### Coste total

```python
def calcular_coste_total(
    graph,
    poses,
    pose_prior=None,
    informacion_prior=None,
):
    """Calcula coste relativo, coste del prior y coste total."""

    relativo = calcular_coste_relativo(graph, poses)

    if pose_prior is None or informacion_prior is None:
        prior = {
            "residual": np.zeros(3, dtype=float),
            "cost": 0.0,
        }
    else:
        prior = calcular_coste_prior(
            poses["x0"],
            pose_prior,
            informacion_prior,
        )

    return {
        "relative": relativo,
        "prior": prior,
        "total_cost": relativo["cost"] + prior["cost"],
    }
```

Sin prior:

$$
F_{\mathrm{total}}=F_{\mathrm{rel}}
$$

Con prior:

$$
F_{\mathrm{total}}
=
F_{\mathrm{rel}}
+
F_0
$$

La función devuelve por separado el resultado relativo, el resultado del prior y la suma total.

---

#### Creación del grafo sin prior

```python
def crear_grafo_sin_prior(poses_base):
    """Crea un pose graph conectado formado solo por restricciones relativas."""

    poses_base = {
        nombre: validar_pose(pose, nombre)
        for nombre, pose in poses_base.items()
    }
    mediciones = crear_mediciones_relativas(poses_base)
    covarianza = crear_covarianza_diagonal(SIGMAS_RELATIVAS)
    informacion = calcular_matriz_informacion(covarianza)

    graph = nx.Graph()
    graph.graph["name"] = "Pose graph relativo sin prior"
    graph.graph["gauge_dof_expected"] = 3
    graph.graph["reference_frame"] = "no fijado"

    for nombre, pose in poses_base.items():
        graph.add_node(
            nombre,
            node_type="pose",
            dimension=3,
            estimate=pose.copy(),
            label=nombre,
        )

    for origen, destino, sensor in ARISTAS_RELATIVAS:
        graph.add_edge(
            origen,
            destino,
            edge_type="relative_pose",
            origin=origen,
            target=destino,
            sensor=sensor,
            measurement=mediciones[(origen, destino)].copy(),
            covariance=covarianza.copy(),
            information=informacion.copy(),
            residual_model="z_ij^-1 ⊕ (x_i^-1 ⊕ x_j)",
            cost_model="e_ij.T @ Omega_ij @ e_ij",
        )

    return graph
```

El pose graph contiene cuatro nodos:

```text
x0
x1
x2
x3
```

y cuatro restricciones:

```text
x0 ── x1
x1 ── x2
x2 ── x3
x3 ── x0
```

Cada nodo almacena:

```text
node_type = pose
dimension = 3
estimate
label
```

Cada arista almacena:

```text
edge_type = relative_pose
origin
target
sensor
measurement
covariance
information
residual_model
cost_model
```

El grafo declara que espera tres grados de libertad de gauge y que su sistema de referencia todavía no está fijado.

---

#### Adición del factor prior

```python
def agregar_prior_al_grafo(
    graph,
    pose_prior,
    sigmas_prior,
):
    """Devuelve una copia del pose graph con un factor prior sobre x0."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("Se esperaba un nx.Graph no dirigido.")
    if "x0" not in graph:
        raise ValueError("El grafo debe contener la pose x0.")

    pose_prior = validar_pose(pose_prior, "pose prior")
    covarianza = crear_covarianza_diagonal(sigmas_prior)
    informacion = calcular_matriz_informacion(covarianza)

    anchored = graph.copy()
    anchored.graph["name"] = "Pose graph con prior sobre x0"
    anchored.graph["reference_frame"] = "definido por el prior"
    anchored.graph["prior_node"] = "prior_x0"

    anchored.add_node(
        "prior_x0",
        node_type="prior_factor",
        dimension=3,
        label="prior x0",
        measurement=pose_prior.copy(),
        covariance=covarianza.copy(),
        information=informacion.copy(),
        factor_type="unary_prior",
    )
    anchored.add_edge(
        "prior_x0",
        "x0",
        edge_type="prior",
        measurement=pose_prior.copy(),
        covariance=covarianza.copy(),
        information=informacion.copy(),
        residual_model="prior^-1 ⊕ x0",
        cost_model="e_0.T @ Omega_0 @ e_0",
    )

    return anchored
```

El grafo anclado añade:

```text
prior_x0 ── x0
```

El nuevo nodo tiene tipo:

```text
prior_factor
```

y la arista utiliza:

```text
residual_model = prior^-1 ⊕ x0
cost_model     = e_0.T @ Omega_0 @ e_0
```

El grado del factor es uno, por lo que representa una restricción unaria.

---

#### Lectura del prior almacenado

```python
def obtener_datos_prior(graph_with_prior):
    """Extrae la medición y la información del factor prior."""

    if "prior_x0" not in graph_with_prior:
        raise ValueError("El grafo anclado no contiene el factor prior_x0.")

    datos = graph_with_prior.nodes["prior_x0"]
    return datos["measurement"], datos["information"]
```

La medición absoluta y su información se recuperan desde el propio factor, de modo que los cálculos posteriores usan los datos almacenados en el grafo.

---

#### Vector de variables

```python
def obtener_nombres_poses(graph):
    """Devuelve los nodos pose ordenados por su índice numérico."""

    nombres = [
        nodo
        for nodo, datos in graph.nodes(data=True)
        if datos.get("node_type") == "pose"
    ]
    return sorted(nombres, key=lambda nombre: int(nombre[1:]))
```

```python
def poses_a_vector(poses, nombres):
    """Apila las poses en un único vector de optimización."""

    return np.concatenate(
        [validar_pose(poses[nombre], nombre) for nombre in nombres]
    )
```

```python
def vector_a_poses(vector, nombres):
    """Reconstruye el diccionario de poses desde el vector apilado."""

    vector = np.asarray(vector, dtype=float)

    if vector.shape != (3 * len(nombres),):
        raise ValueError("El vector no coincide con el número de poses.")

    poses = {}
    for indice, nombre in enumerate(nombres):
        pose = vector[3 * indice : 3 * indice + 3].copy()
        pose[2] = normalizar_angulo(pose[2])
        poses[nombre] = pose

    return poses
```

Las poses se ordenan como:

```text
x0, x1, x2, x3
```

y se apilan en un vector de doce componentes:

$$
X\in\mathbb{R}^{12}
$$

La operación inversa reconstruye el diccionario de poses y vuelve a normalizar los ángulos.

---

#### Residuos ponderados

```python
def raiz_informacion(informacion):
    """Devuelve L^T para que ||L^T e||² = e^T Omega e."""

    informacion = np.asarray(informacion, dtype=float)
    return np.linalg.cholesky(informacion).T
```

```python
def construir_vector_residuos_ponderados(
    graph,
    poses,
    incluir_prior=False,
):
    """Apila residuos relativos y, opcionalmente, el residuo del prior."""

    valores = []

    for _, _, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            continue

        origen = datos["origin"]
        destino = datos["target"]
        prediccion = calcular_prediccion_relativa(
            poses[origen],
            poses[destino],
        )
        residuo = calcular_residuo_relativo(
            datos["measurement"],
            prediccion,
        )
        valores.append(raiz_informacion(datos["information"]) @ residuo)

    if incluir_prior:
        pose_prior, informacion_prior = obtener_datos_prior(graph)
        residuo_prior = calcular_residuo_prior(poses["x0"], pose_prior)
        valores.append(raiz_informacion(informacion_prior) @ residuo_prior)

    if not valores:
        return np.empty(0, dtype=float)

    return np.concatenate(valores)
```

Mediante Cholesky:

$$
\Omega=LL^T
$$

se cumple:

$$
\lVert L^Te\rVert^2=e^T\Omega e
$$

Sin prior se apilan cuatro residuos de tres componentes:

$$
r_{\mathrm{sin}}\in\mathbb{R}^{12}
$$

Con prior se añaden tres componentes:

$$
r_{\mathrm{con}}\in\mathbb{R}^{15}
$$

---

#### Jacobiano numérico

```python
def construir_jacobiano_numerico(
    graph,
    poses,
    incluir_prior=False,
    epsilon=1e-7,
):
    """Calcula por diferencias centrales el jacobiano de los residuos."""

    epsilon = float(epsilon)
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    nombres = obtener_nombres_poses(graph)
    vector = poses_a_vector(poses, nombres)
    referencia = construir_vector_residuos_ponderados(
        graph,
        poses,
        incluir_prior=incluir_prior,
    )
    jacobiano = np.zeros((referencia.size, vector.size), dtype=float)

    for columna in range(vector.size):
        positivo = vector.copy()
        negativo = vector.copy()
        positivo[columna] += epsilon
        negativo[columna] -= epsilon

        poses_positivas = vector_a_poses(positivo, nombres)
        poses_negativas = vector_a_poses(negativo, nombres)

        residual_positivo = construir_vector_residuos_ponderados(
            graph,
            poses_positivas,
            incluir_prior=incluir_prior,
        )
        residual_negativo = construir_vector_residuos_ponderados(
            graph,
            poses_negativas,
            incluir_prior=incluir_prior,
        )

        jacobiano[:, columna] = (
            residual_positivo - residual_negativo
        ) / (2.0 * epsilon)

    return jacobiano
```

Cada columna se aproxima mediante diferencias centrales:

$$
J_{:,k}
\approx
\frac{
r(X+\varepsilon e_k)
-
r(X-\varepsilon e_k)
}{
2\varepsilon
}
$$

Se utiliza:

```text
epsilon = 1e-7
```

Los tamaños calculados son:

```text
sin prior:
J = 12 × 12

con prior:
J = 15 × 12
```

---

#### Direcciones de gauge

```python
def construir_direcciones_gauge(poses, nombres):
    """Construye traslación x, traslación y y rotación global infinitesimal."""

    numero_variables = 3 * len(nombres)
    traslacion_x = np.zeros(numero_variables, dtype=float)
    traslacion_y = np.zeros(numero_variables, dtype=float)
    rotacion = np.zeros(numero_variables, dtype=float)

    for indice, nombre in enumerate(nombres):
        x, y, _ = poses[nombre]
        traslacion_x[3 * indice] = 1.0
        traslacion_y[3 * indice + 1] = 1.0
        rotacion[3 * indice] = -y
        rotacion[3 * indice + 1] = x
        rotacion[3 * indice + 2] = 1.0

    return {
        "translation_x": traslacion_x,
        "translation_y": traslacion_y,
        "rotation": rotacion,
    }
```

Se construyen explícitamente tres perturbaciones infinitesimales:

```text
translation_x
translation_y
rotation
```

Para la rotación global, cada posición recibe:

$$
\delta p_i=
\begin{bmatrix}
-y_i\\
x_i
\end{bmatrix}
$$

y cada orientación:

$$
\delta\theta_i=1
$$

Estas tres direcciones representan las dos traslaciones y la rotación global de un pose graph 2D.

---

#### Rango, nulidad y Hessiana

```python
def analizar_rango_y_nulidad(jacobiano, tolerancia=1e-5):
    """Calcula rango, nulidad, Hessiana aproximada y valores singulares."""

    jacobiano = np.asarray(jacobiano, dtype=float)

    if jacobiano.ndim != 2:
        raise ValueError("El jacobiano debe ser bidimensional.")

    singulares = np.linalg.svd(jacobiano, compute_uv=False)
    rango = int(np.sum(singulares > tolerancia))
    nulidad = int(jacobiano.shape[1] - rango)
    hessiana = jacobiano.T @ jacobiano
    autovalores_hessiana = np.linalg.eigvalsh(hessiana)

    return {
        "shape": jacobiano.shape,
        "rank": rango,
        "nullity": nulidad,
        "singular_values": singulares,
        "hessian": hessiana,
        "hessian_eigenvalues": autovalores_hessiana,
        "condition_nonzero": float(
            singulares[0] / singulares[rango - 1]
        ) if rango > 0 else float("inf"),
    }
```

El rango se calcula a partir de los valores singulares.

La nulidad es:

$$
\operatorname{nulidad}(J)
=
n-\operatorname{rango}(J)
$$

También se construye la Hessiana aproximada:

$$
H=J^TJ
$$

Los resultados son:

| Situación | Forma de $J$ | Rango | Nulidad |
|---|---:|---:|---:|
| Sin prior | `(12, 12)` | `9` | `3` |
| Con prior | `(15, 12)` | `12` | `0` |

El sistema relativo pierde exactamente tres grados de libertad. El prior completo recupera el rango total.

---

#### Análisis de observabilidad

```python
def analizar_observabilidad(graph_without_prior, graph_with_prior, poses):
    """Compara rango y espacio nulo antes y después de añadir el prior."""

    jacobiano_sin = construir_jacobiano_numerico(
        graph_without_prior,
        poses,
        incluir_prior=False,
    )
    jacobiano_con = construir_jacobiano_numerico(
        graph_with_prior,
        poses,
        incluir_prior=True,
    )

    analisis_sin = analizar_rango_y_nulidad(jacobiano_sin)
    analisis_con = analizar_rango_y_nulidad(jacobiano_con)

    nombres = obtener_nombres_poses(graph_without_prior)
    direcciones = construir_direcciones_gauge(poses, nombres)
    normas = {
        nombre: float(np.linalg.norm(jacobiano_sin @ direccion))
        for nombre, direccion in direcciones.items()
    }

    return {
        "jacobian_without_prior": jacobiano_sin,
        "jacobian_with_prior": jacobiano_con,
        "without_prior": analisis_sin,
        "with_prior": analisis_con,
        "gauge_directions": direcciones,
        "gauge_projection_norms": normas,
    }
```

La función comprueba que las direcciones globales pertenecen al espacio nulo:

$$
J_{\mathrm{sin}}v\approx0
$$

Los resultados son:

| Dirección | $\lVert Jv\rVert$ |
|---|---:|
| `translation_x` | `1.748055232613e-08` |
| `translation_y` | `2.835903879455e-08` |
| `rotation` | `1.966932712020e-07` |

Los valores cercanos a cero demuestran que esas perturbaciones no cambian los residuos relativos.

---

#### Configuraciones equivalentes

```python
def crear_configuraciones_equivalentes(
    graph_without_prior,
    graph_with_prior,
    poses_base,
):
    """Crea tres copias globales del mismo pose graph y evalúa sus costes."""

    pose_prior, informacion_prior = obtener_datos_prior(graph_with_prior)
    especificaciones = [
        (
            "A",
            "Original",
            np.array([0.0, 0.0, 0.0], dtype=float),
        ),
        (
            "B",
            "Trasladada",
            TRANSFORMACION_TRASLADADA,
        ),
        (
            "C",
            "Rotada y trasladada",
            TRANSFORMACION_ROTADA,
        ),
    ]

    configuraciones = []

    for identificador, nombre, transformacion in especificaciones:
        poses = aplicar_transformacion_global(poses_base, transformacion)
        sin_prior = calcular_coste_total(graph_without_prior, poses)
        con_prior = calcular_coste_total(
            graph_without_prior,
            poses,
            pose_prior=pose_prior,
            informacion_prior=informacion_prior,
        )

        configuraciones.append(
            {
                "id": identificador,
                "name": nombre,
                "transform": transformacion.copy(),
                "poses": poses,
                "relative_cost": sin_prior["relative"]["cost"],
                "prior_residual": con_prior["prior"]["residual"],
                "prior_cost": con_prior["prior"]["cost"],
                "total_cost": con_prior["total_cost"],
            }
        )

    return configuraciones
```

Las transformaciones utilizadas son:

```text
A:
(0.0 m, 0.0 m, 0°)

B:
(3.4 m, 1.45 m, 0°)

C:
(-1.2 m, 2.35 m, 35°)
```

Los costes calculados son:

| Configuración | Descripción | Transformación global | Coste relativo | Coste del prior | Coste total |
|---|---|---|---:|---:|---:|
| `A` | Original | `(0.000000, 0.000000, 0.000000°)` | `0.524691358` | `0.000000` | `0.524691` |
| `B` | Trasladada | `(3.400000, 1.450000, 0.000000°)` | `0.524691358` | `1366.250000` | `1366.774691` |
| `C` | Rotada y trasladada | `(-1.200000, 2.350000, 35.000000°)` | `0.524691358` | `1002.500000` | `1003.024691` |

La tabla demuestra que:

```text
el coste relativo no cambia

el prior selecciona una referencia global
```

---

#### Evaluación de transformaciones intermedias

```python
def evaluar_transformacion_dinamica(
    graph_without_prior,
    graph_with_prior,
    poses_base,
    transformacion,
):
    """Evalúa una transformación global intermedia para la animación."""

    poses = aplicar_transformacion_global(poses_base, transformacion)
    pose_prior, informacion_prior = obtener_datos_prior(graph_with_prior)
    evaluacion = calcular_coste_total(
        graph_without_prior,
        poses,
        pose_prior=pose_prior,
        informacion_prior=informacion_prior,
    )

    return {
        "transform": transformacion.copy(),
        "poses": poses,
        "relative_cost": evaluacion["relative"]["cost"],
        "prior_residual": evaluacion["prior"]["residual"],
        "prior_cost": evaluacion["prior"]["cost"],
        "total_cost": evaluacion["total_cost"],
    }
```

La función permite estudiar cualquier transformación global intermedia y devuelve:

```text
poses transformadas
coste relativo
residuo del prior
coste del prior
coste total
```

Aunque estos valores se usan posteriormente en la demostración visual, todo el cálculo pertenece al script principal.

---

#### Validación del grafo relativo

```python
def validar_grafo_sin_prior(graph):
    """Valida la estructura y las matrices del pose graph relativo."""

    if not isinstance(graph, nx.Graph) or graph.is_directed():
        raise TypeError("El pose graph debe ser un nx.Graph no dirigido.")

    expected_nodes = set(POSES_BASE)
    if set(graph.nodes()) != expected_nodes:
        raise ValueError("El grafo sin prior debe contener x0, x1, x2 y x3.")
    if not nx.is_connected(graph):
        raise ValueError("El pose graph relativo debe ser conectado.")
    if graph.number_of_edges() != len(ARISTAS_RELATIVAS):
        raise ValueError("El número de restricciones relativas es incorrecto.")

    for node in expected_nodes:
        if graph.nodes[node].get("node_type") != "pose":
            raise ValueError(f"{node} debe representar una pose.")
        validar_pose(graph.nodes[node]["estimate"], node)

    for origen, destino, datos in graph.edges(data=True):
        if datos.get("edge_type") != "relative_pose":
            raise ValueError("El grafo sin prior solo puede contener aristas relativas.")
        if datos.get("origin") not in expected_nodes or datos.get("target") not in expected_nodes:
            raise ValueError("La orientación almacenada de una arista no es válida.")
        validar_pose(datos["measurement"], "medición relativa")
        covarianza = np.asarray(datos["covariance"], dtype=float)
        informacion = np.asarray(datos["information"], dtype=float)
        if not np.allclose(
            covarianza @ informacion,
            np.eye(3),
            atol=1e-10,
        ):
            raise ValueError("Sigma Omega debe ser aproximadamente la identidad.")
```

Se comprueba:

- que el grafo sea no dirigido;
- que contenga exactamente cuatro poses;
- que sea conectado;
- que tenga cuatro restricciones;
- que todas las poses y mediciones sean válidas;
- que todas las aristas sean relativas;
- que $\Sigma\Omega$ sea aproximadamente la identidad.

---

#### Validación del grafo con prior

```python
def validar_grafo_con_prior(graph):
    """Valida el factor unario y su conexión con x0."""

    if "prior_x0" not in graph:
        raise ValueError("Falta el factor prior_x0.")
    if graph.nodes["prior_x0"].get("node_type") != "prior_factor":
        raise ValueError("prior_x0 debe ser un factor prior.")
    if not graph.has_edge("prior_x0", "x0"):
        raise ValueError("El factor prior debe estar conectado a x0.")
    if graph.degree("prior_x0") != 1:
        raise ValueError("Un factor prior debe ser unario.")

    datos = graph.edges["prior_x0", "x0"]
    if datos.get("edge_type") != "prior":
        raise ValueError("La arista del factor debe tener tipo prior.")

    pose_prior, informacion = obtener_datos_prior(graph)
    validar_pose(pose_prior, "pose prior")
    if np.any(np.linalg.eigvalsh(informacion) <= 0.0):
        raise ValueError("La información del prior debe ser definida positiva.")
```

El factor prior debe:

- existir;
- tener tipo `prior_factor`;
- estar conectado con `x0`;
- tener grado uno;
- contener una información definida positiva.

---

#### Validación de la invariancia global

```python
def validar_invariancia_global(graph, configurations, tolerancia=1e-8):
    """Comprueba que todas las copias tengan el mismo coste relativo."""

    costes = [configuracion["relative_cost"] for configuracion in configurations]

    if not np.allclose(costes, costes[0], atol=tolerancia, rtol=0.0):
        raise ValueError("El coste relativo cambió bajo una transformación global.")

    reference = configurations[0]["poses"]

    for configuration in configurations[1:]:
        for origen, destino, _ in ARISTAS_RELATIVAS:
            prediccion_referencia = calcular_prediccion_relativa(
                reference[origen],
                reference[destino],
            )
            prediccion_transformada = calcular_prediccion_relativa(
                configuration["poses"][origen],
                configuration["poses"][destino],
            )

            if not np.allclose(
                prediccion_referencia,
                prediccion_transformada,
                atol=1e-9,
            ):
                raise ValueError(
                    "Una predicción relativa cambió al mover todo el grafo."
                )
```

La función exige:

$$
F_{\mathrm{rel}}(A)
=
F_{\mathrm{rel}}(B)
=
F_{\mathrm{rel}}(C)
$$

Además, compara arista por arista las predicciones relativas antes y después de transformar el grafo.

---

#### Validación del anclaje

```python
def validar_anclaje(configurations, observability):
    """Comprueba que el prior seleccione la configuración de referencia."""

    original, translated, rotated = configurations

    if original["prior_cost"] > 1e-10:
        raise ValueError("La configuración original debe satisfacer el prior.")
    if translated["prior_cost"] <= original["prior_cost"]:
        raise ValueError("La configuración trasladada debe incumplir el prior.")
    if rotated["prior_cost"] <= original["prior_cost"]:
        raise ValueError("La configuración rotada debe incumplir el prior.")

    if observability["without_prior"]["nullity"] != 3:
        raise ValueError("El grafo SE(2) sin prior debe tener nulidad tres.")
    if observability["with_prior"]["nullity"] != 0:
        raise ValueError("El prior completo debe eliminar la nulidad global.")

    for nombre, norma in observability["gauge_projection_norms"].items():
        if norma > 2e-5:
            raise ValueError(
                f"La dirección de gauge {nombre} no pertenece al espacio nulo."
            )
```

Se comprueba que:

```text
A satisface el prior

B incumple el prior

C incumple el prior

nulidad sin prior = 3

nulidad con prior = 0
```

También se verifica que las tres direcciones construidas pertenezcan numéricamente al espacio nulo del jacobiano relativo.

---

#### Validación completa

```python
def validar_resultados(
    graph_without_prior,
    graph_with_prior,
    configurations,
    observability,
    states,
):
    """Ejecuta todas las comprobaciones matemáticas y didácticas."""

    validar_grafo_sin_prior(graph_without_prior)
    validar_grafo_con_prior(graph_with_prior)
    validar_invariancia_global(graph_without_prior, configurations)
    validar_anclaje(configurations, observability)

    if len(states) < 50:
        raise ValueError("La demostración debe contener al menos cincuenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if not states[-1].get("show_prior"):
        raise ValueError("La imagen final debe mostrar el factor prior.")
    if not states[-1].get("show_rank_with"):
        raise ValueError("La imagen final debe mostrar el rango con prior.")
```

La validación final reúne las comprobaciones estructurales, geométricas y numéricas.

Los resultados principales son:

| Magnitud | Valor |
|---|---:|
| Poses | `4` |
| Restricciones relativas | `4` |
| Nodos sin prior | `4` |
| Nodos con prior | `5` |
| Aristas sin prior | `4` |
| Aristas con prior | `5` |
| Estados de la demostración | `65` |
| Coste relativo común | `0.524691358` |
| Rango sin prior | `9` |
| Nulidad sin prior | `3` |
| Rango con prior | `12` |
| Nulidad con prior | `0` |

La idea central del código es:

```text
las restricciones relativas fijan la forma

una transformación global común
no altera esa forma

sin prior existen tres libertades globales

el factor prior fija el marco
y elimina la nulidad
```

---

### 5.5.46. Resultado visual

![Priors y anclaje del grafo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/05_prior_anclaje_grafo.png)

La imagen compara el pose graph sin prior y con prior.

En el panel **sin prior** aparecen tres copias de la misma geometría:

```text
A:
original

B:
trasladada

C:
rotada y trasladada
```

Las tres poseen:

- las mismas restricciones relativas;
- las mismas predicciones;
- los mismos residuos;
- el mismo coste relativo;
- distinta posición y orientación global.

El panel indica:

```text
rango = 9
nulidad = 3
```

Las tres direcciones no observables son:

```text
traslación global en x
traslación global en y
rotación global
```

En el panel **con prior**, el factor `prior_x0` se conecta únicamente a `x0` y define:

```text
x0 = (0 m, 0 m, 0°)
```

La configuración original tiene coste de prior cero. Las copias trasladada y rotada mantienen el mismo coste relativo, pero reciben una penalización absoluta elevada.

El sistema pasa a:

```text
rango = 12
nulidad = 0
```

La figura permite distinguir:

```text
coste relativo:
coherencia interna del grafo

coste del prior:
compatibilidad con el sistema mundial
```

También conecta el anclaje con GPS, landmarks conocidos, rumbo absoluto y Pose Graph SLAM.

---

### 5.5.47. Vídeo o demostración visual

[05_prior_anclaje_grafo.webm](https://github.com/user-attachments/assets/3d53cd01-da50-4206-bfd5-2d039adaaca2)

El vídeo recoge toda la demostración desde la creación del grafo hasta su anclaje final.

La secuencia comienza añadiendo las poses:

```text
x0
x1
x2
x3
```

Después se incorporan:

```text
tres restricciones de odometría
un cierre de ciclo
```

Una vez construida la geometría se muestra el coste relativo:


$$
F_{\mathrm{rel}}
=
0.524691358
$$

A continuación, todas las poses se trasladan juntas.

Durante este movimiento:

```text
cambian las coordenadas globales

no cambian las relaciones entre poses

no cambia el coste relativo
```

Después se aplica una rotación y una traslación globales, verificando de nuevo:

$$
(x_i')^{-1}\oplus x_j'
=
x_i^{-1}\oplus x_j
$$

La animación presenta las tres configuraciones equivalentes y las tres libertades de gauge de $SE(2)$:

```text
tx
ty
rotación
```

El jacobiano sin prior muestra:

```text
forma   = (12, 12)
rango   = 9
nulidad = 3
```

Después aparece el factor:

```text
prior_x0
```

conectado a `x0`.

El prior establece:

$$
x_0=
\begin{bmatrix}
0\\
0\\
0
\end{bmatrix}
$$

La configuración original mantiene:

```text
coste del prior = 0
```

Las otras configuraciones pasan a tener:


```text
configuración B:
Fprior = 1366.250000

configuración C:
Fprior = 1002.500000
```

El vídeo permite observar que el coste relativo sigue siendo idéntico, pero el coste total deja de ser invariante.

Finalmente se compara:

```text
sin prior:
rango 9
nulidad 3

con prior:
rango 12
nulidad 0
```

La demostración termina conectando el prior con:

- el origen local del mapa;
- una pose inicial fijada;
- GPS;
- landmarks conocidos;
- rumbo absoluto;
- Pose Graph SLAM.

La idea final es:

```text
las aristas relativas fijan la forma

el prior fija el marco global

sin prior el grafo puede flotar

con prior la solución queda expresada
en coordenadas concretas
```

---

### 5.5.48. Resumen rápido

- Las restricciones relativas no determinan la posición global del grafo.
- Un grafo conectado de poses 2D suele tener tres grados de libertad de gauge.
- Estos grados corresponden a dos traslaciones y una rotación.
- Todas las poses pueden transformarse juntas sin cambiar los residuos relativos.
- Las soluciones relacionadas globalmente son equivalentes.
- El grafo puede conservar su forma y seguir flotando.
- Un prior aporta información absoluta.
- Un prior sobre una pose es un factor unario.
- Un prior completo puede fijar posición y orientación.
- Un prior parcial solo restringe algunas componentes.
- Un prior duro fija una variable exactamente.
- Un prior blando utiliza una covarianza finita.
- Una estimación inicial no sustituye a un prior.
- El origen del mapa puede elegirse fijando la primera pose.
- Un mapa local anclado no está necesariamente georreferenciado.
- Un landmark conocido puede transmitir información absoluta.
- El efecto del landmark depende del modelo de observación.
- GPS suele restringir posición, pero no siempre orientación.
- Una brújula puede aportar rumbo absoluto.
- Cada componente desconectada posee su propio gauge.
- Un cierre de ciclo mejora la consistencia, pero no fija el mundo.
- El prior añade un término a la función de coste.
- Sin prior, el coste es invariante ante una transformación global.
- Las direcciones de gauge pertenecen al espacio nulo del jacobiano.
- La Hessiana puede ser singular.
- Fijar una variable elimina sus grados de libertad del sistema.
- Un prior fuerte puede aproximar un anclaje duro.
- No debe utilizarse información literalmente infinita.
- Priors incompatibles producen compromisos y coste alto.
- Varios priors físicos pueden fusionarse según sus incertidumbres.
- Un prior de gauge puede ser solo una convención de coordenadas.
- Un prior físico representa una observación absoluta.
- La marginalización puede crear nuevos factores prior.
- En Pose Graph SLAM suele fijarse la primera pose.
- El anclaje convierte una familia de soluciones equivalentes en una representación concreta.

---

### 5.5.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones) | Introduce restricciones relativas y factores |
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Permite construir el residuo del prior |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | El prior añade un término absoluto al coste global |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | La información del prior determina su rigidez |
| Pose Graph SLAM | Suele anclar la primera pose para eliminar el gauge |
| Origen del mapa | El prior define las coordenadas en las que se expresa la trayectoria |
| Landmarks conocidos | Pueden aportar referencias absolutas |
| GPS | Añade factores de posición global |
| Brújula e IMU | Pueden aportar orientación absoluta |
| Cierres de ciclo | Corrigen la geometría relativa, pero no sustituyen al prior |
| Espacio nulo | Describe las direcciones no observables |
| Hessiana | Resulta singular cuando el gauge no está fijado |
| Optimización no lineal | Necesita un sistema suficientemente restringido |
| Marginalización | Puede producir factores prior sobre variables restantes |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam) | Combina priors, odometría, observaciones y cierres de ciclo |

---

### 5.5.50. Siguiente lectura recomendada

Después de comprender los priors, la continuidad natural es:

```text
restricciones relativas
→ libertad global
→ espacio nulo
→ prior
→ sistema de referencia
→ Hessiana con rango suficiente
→ optimización
```

Las siguientes lecturas recomendadas son:

1. **Observabilidad y espacio nulo**  
   Para estudiar qué combinaciones de variables pueden determinarse realmente.

2. **Jacobianos y linealización**  
   Para ver cómo aparecen las direcciones de gauge en el sistema lineal.

3. **Gauss-Newton y Levenberg–Marquardt**  
   Para resolver el sistema una vez anclado.

4. **Landmarks conocidos y GPS**  
   Para introducir priors físicos con incertidumbre.

5. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam)  
   Para combinar el prior con todas las restricciones de una trayectoria.

> **Idea de continuidad:**  
> Las aristas relativas determinan la forma del mapa, pero no el marco en el que se expresa. Un prior elimina esa ambigüedad y convierte una familia de soluciones equivalentes en una representación concreta.

---

<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

En los apartados anteriores se ha visto cómo construir residuos, ponderarlos mediante matrices de información y fijar el sistema de referencia con un prior.

El siguiente paso consiste en encontrar los valores de las variables que minimizan el coste total.

En algunos problemas sencillos, el mínimo puede calcularse mediante una fórmula cerrada. Sin embargo, en SLAM aparecen:

- rotaciones;
- composiciones de poses;
- proyecciones de cámara;
- distancias;
- transformaciones entre sistemas de referencia;
- modelos de sensores no lineales.

Por ello, la función de coste suele ser no lineal.

```text
problema lineal
→ puede resolverse directamente

problema no lineal
→ se aproxima localmente
→ se calcula una actualización
→ se repite el proceso
```

La idea general es:

$$
x^{(0)}
\rightarrow
x^{(1)}
\rightarrow
x^{(2)}
\rightarrow
\cdots
\rightarrow
x^*
$$

donde cada nueva estimación intenta reducir:

$$
F(x)
=
\sum_k
e_k(x)^T
\Omega_k
e_k(x)
$$

```mermaid
flowchart LR
    A["Estimación inicial x⁽⁰⁾"]
    B["Calcular residuos"]
    C["Calcular coste"]
    D["Linealizar"]
    E["Resolver actualización Δx"]
    F["Actualizar x ← x ⊕ Δx"]
    G{"¿Convergencia?"}
    H["Solución final"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    F --> G
    G -- "No" --> B
    G -- "Sí" --> H

    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam"
```

---

### 5.6.1. Idea central

La optimización no lineal no intenta resolver todo el problema de una sola vez.

Trabaja de forma iterativa:

1. parte de una estimación inicial;
2. calcula el error actual;
3. aproxima localmente el problema;
4. obtiene una corrección;
5. actualiza las variables;
6. vuelve a evaluar el coste;
7. repite hasta converger.

La aproximación local suele ser válida únicamente cerca de la estimación actual.

---

### 5.6.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir un problema lineal de uno no lineal;
2. reconocer funciones de coste no lineales;
3. interpretar una estimación inicial;
4. entender qué significa iterar;
5. construir residuos para un ajuste de curva;
6. definir una función objetivo;
7. interpretar la superficie de coste;
8. comprender la linealización local;
9. utilizar una expansión de Taylor de primer orden;
10. interpretar el jacobiano;
11. relacionar jacobiano y sensibilidad;
12. construir un sistema lineal aproximado;
13. interpretar el vector de incremento;
14. entender la actualización de parámetros;
15. interpretar descenso del coste;
16. distinguir convergencia y divergencia;
17. definir criterios de parada;
18. comprender el método de descenso por gradiente;
19. comprender la idea de Newton;
20. comprender Gauss-Newton;
21. comprender Levenberg-Marquardt;
22. interpretar amortiguación o *damping*;
23. reconocer la importancia de la inicialización;
24. reconocer mínimos locales;
25. reconocer regiones planas;
26. reconocer problemas mal condicionados;
27. interpretar el tamaño del paso;
28. distinguir paso aceptado y rechazado;
29. comprender el papel de la matriz Hessiana;
30. reconocer la aproximación \(J^T\Omega J\);
31. interpretar el gradiente \(J^T\Omega e\);
32. entender el efecto de los pesos;
33. reconocer la necesidad de normalizar escalas;
34. interpretar curvas de coste por iteración;
35. comprobar que el coste disminuye;
36. detectar oscilaciones;
37. detectar pasos demasiado grandes;
38. detectar convergencia lenta;
39. comprender el ajuste de curvas;
40. conectar el ajuste de curvas con SLAM;
41. interpretar una actualización en poses;
42. reconocer la diferencia entre suma y composición;
43. comprender la retractación sobre variedades;
44. entender por qué las rotaciones requieren cuidado;
45. distinguir error geométrico y error algebraico;
46. reconocer el papel de los priors;
47. conectar el método con Gauss-Newton;
48. conectar el método con Levenberg-Marquardt;
49. conectar el método con Graph SLAM;
50. interpretar el resultado final de una optimización iterativa.

---

### 5.6.3. Problema lineal

Un modelo es lineal en sus parámetros cuando puede escribirse como:

$$
y=Ax
$$

o, con un término independiente:

$$
y=Ax+b
$$

En mínimos cuadrados lineales se busca:

$$
x^*
=
\arg\min_x
\lVert Ax-b\rVert^2
$$

Las ecuaciones normales son:

$$
A^TAx=A^Tb
$$

Si el sistema está bien condicionado y tiene rango suficiente, puede resolverse directamente.

---

### 5.6.4. Problema no lineal

Un problema es no lineal cuando el modelo depende de los parámetros de forma no lineal.

Ejemplos:

$$
y=a\sin(bx+c)
$$

$$
y=ae^{bx}
$$

$$
y=\frac{a}{1+e^{-b(x-c)}}
$$

$$
z_{ij}\approx x_i^{-1}\oplus x_j
$$

En estos casos no suele existir una fórmula directa sencilla para obtener todos los parámetros óptimos.

---

### 5.6.5. No linealidad en SLAM

En Pose Graph SLAM, una medición relativa puede modelarse como:

$$
\hat z_{ij}(x)
=
x_i^{-1}\oplus x_j
$$

La inversa y la composición de poses incluyen:

- senos;
- cosenos;
- productos entre variables;
- normalización angular.

Por tanto, el residuo:

$$
e_{ij}(x)
=
z_{ij}^{-1}
\oplus
\hat z_{ij}(x)
$$

es no lineal respecto a las poses.

---

### 5.6.6. No linealidad en una cámara

En una cámara pinhole:

$$
u=f_x\frac{X}{Z}+c_x
$$

$$
v=f_y\frac{Y}{Z}+c_y
$$

La división por \(Z\) hace que la proyección sea no lineal.

En Bundle Adjustment se optimizan simultáneamente:

- poses de cámara;
- posiciones de puntos 3D;
- a veces parámetros intrínsecos.

---

### 5.6.7. Ejemplo de ajuste de curva

Consideremos puntos medidos:

$$
(x_k,y_k)
$$

y un modelo no lineal:

$$
\hat y(x;a,b,c)
=
a\sin(bx+c)
$$

El vector de parámetros es:

$$
\theta=
\begin{bmatrix}
a\\
b\\
c
\end{bmatrix}
$$

Para cada punto se define el residuo:

$$
e_k(\theta)
=
y_k-\hat y(x_k;\theta)
$$

---

### 5.6.8. Función de coste del ajuste

El coste no ponderado es:

$$
F(\theta)
=
\sum_{k=1}^{m}
e_k(\theta)^2
$$

Si cada observación tiene una varianza diferente:

$$
F(\theta)
=
\sum_{k=1}^{m}
w_ke_k(\theta)^2
$$

con:

$$
w_k=\frac{1}{\sigma_k^2}
$$

La optimización busca:

$$
\theta^*
=
\arg\min_\theta
F(\theta)
$$

---

### 5.6.9. Curva inicial

Antes de optimizar se dispone de una estimación:

$$
\theta^{(0)}
$$

La curva inicial puede estar:

- desplazada;
- demasiado alta;
- demasiado baja;
- con frecuencia incorrecta;
- con fase incorrecta.

La calidad de esta estimación afecta al proceso de convergencia.

---

### 5.6.10. Iteración

Una iteración completa contiene:

```text
evaluar el modelo

calcular residuos

calcular el coste

construir una aproximación local

resolver una actualización

modificar los parámetros
```

La iteración \(t\) produce:

$$
\theta^{(t+1)}
=
\theta^{(t)}
+
\Delta\theta^{(t)}
$$

---

### 5.6.11. Superficie de coste

Si existen dos parámetros, el coste puede imaginarse como una superficie:

$$
F(\theta_1,\theta_2)
$$

Las zonas bajas representan mejores ajustes.

Las zonas altas representan errores mayores.

El optimizador intenta desplazarse desde el punto inicial hasta un valle de menor coste.

---

### 5.6.12. Gradiente

El gradiente reúne las derivadas parciales:

$$
\nabla F(\theta)
=
\begin{bmatrix}
\frac{\partial F}{\partial\theta_1}\\
\frac{\partial F}{\partial\theta_2}\\
\vdots\\
\frac{\partial F}{\partial\theta_n}
\end{bmatrix}
$$

Indica la dirección de máximo crecimiento local.

Por tanto:

$$
-\nabla F(\theta)
$$

indica una dirección local de descenso.

---

### 5.6.13. Descenso por gradiente

La actualización básica es:

$$
\theta^{(t+1)}
=
\theta^{(t)}
-
\alpha
\nabla F(\theta^{(t)})
$$

donde \(\alpha\) es la tasa de aprendizaje.

#### \(\alpha\) pequeña

- pasos seguros;
- convergencia lenta.

#### \(\alpha\) grande

- pasos rápidos;
- riesgo de oscilación;
- riesgo de divergencia.

---

### 5.6.14. Limitaciones del descenso por gradiente

El descenso por gradiente utiliza únicamente la pendiente.

No considera directamente la curvatura.

Puede ser lento cuando:

- el valle es estrecho;
- las escalas de los parámetros son muy diferentes;
- existe mala condición;
- el gradiente cambia rápidamente;
- el mínimo se encuentra en una región plana.

---

### 5.6.15. Segunda derivada y curvatura

En una dimensión, la segunda derivada es:

$$
F''(x)
$$

En varias dimensiones se utiliza la Hessiana:

$$
H(\theta)
=
\frac{\partial^2F}
{\partial\theta^2}
$$

La Hessiana describe cómo cambia la pendiente.

Puede utilizarse para adaptar la actualización a la curvatura local.

---

### 5.6.16. Método de Newton

Newton utiliza:

$$
H(\theta)
\Delta\theta
=
-\nabla F(\theta)
$$

y actualiza:

$$
\theta_{\text{nuevo}}
=
\theta+\Delta\theta
$$

En una región donde la aproximación cuadrática es buena, puede converger muy rápidamente.

Sin embargo, calcular la Hessiana exacta puede ser costoso.

---

### 5.6.17. Residuos vectoriales

En mínimos cuadrados no lineales se agrupan todos los residuos:

$$
e(\theta)
=
\begin{bmatrix}
e_1(\theta)\\
e_2(\theta)\\
\vdots\\
e_m(\theta)
\end{bmatrix}
$$

El coste es:

$$
F(\theta)
=
e(\theta)^T
\Omega
e(\theta)
$$

Si las mediciones son independientes, \(\Omega\) puede ser bloque diagonal.

---

### 5.6.18. Linealización local

Alrededor de una estimación actual \(\theta\), se aproxima:

$$
e(\theta+\Delta\theta)
\approx
e(\theta)
+
J(\theta)\Delta\theta
$$

Esta es una expansión de Taylor de primer orden.

El problema original sigue siendo no lineal, pero cada iteración resuelve una aproximación lineal local.

---

### 5.6.19. Jacobiano

El jacobiano contiene las derivadas de los residuos:

$$
J=
\frac{\partial e}{\partial\theta}
$$

Su elemento \(J_{kj}\) es:

$$
J_{kj}
=
\frac{\partial e_k}
{\partial\theta_j}
$$

Indica cuánto cambia el residuo \(e_k\) al modificar el parámetro \(\theta_j\).

---

### 5.6.20. Jacobiano del modelo sinusoidal

Para:

$$
\hat y_k
=
a\sin(bx_k+c)
$$

y:

$$
e_k=y_k-\hat y_k
$$

se obtiene:

$$
\frac{\partial e_k}{\partial a}
=
-\sin(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial b}
=
-a x_k\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial c}
=
-a\cos(bx_k+c)
$$

Cada fila del jacobiano corresponde a un punto medido.

---

### 5.6.21. Problema linealizado

Sustituyendo la aproximación:

$$
e(\theta+\Delta\theta)
\approx
e+J\Delta\theta
$$

el coste local es:

$$
F_{\mathrm{local}}(\Delta\theta)
=
(e+J\Delta\theta)^T
\Omega
(e+J\Delta\theta)
$$

Ahora el problema es cuadrático respecto a \(\Delta\theta\).

---

### 5.6.22. Gauss-Newton

Al derivar el coste linealizado se obtiene:

$$
J^T\Omega J
\Delta\theta
=
-
J^T\Omega e
$$

Se definen:

$$
H_{\mathrm{GN}}
=
J^T\Omega J
$$

$$
g=
J^T\Omega e
$$

y se resuelve:

$$
H_{\mathrm{GN}}
\Delta\theta
=
-g
$$

---

### 5.6.23. Aproximación de la Hessiana

La Hessiana exacta de un coste de mínimos cuadrados contiene dos términos:

$$
H
=
J^T\Omega J
+
\sum_k
e_k
\frac{\partial^2e_k}
{\partial\theta^2}
$$

Gauss-Newton descarta el segundo término:

$$
H\approx J^T\Omega J
$$

Esta aproximación suele funcionar bien cuando los residuos son pequeños cerca de la solución.

---

### 5.6.24. Actualización de Gauss-Newton

Cada iteración realiza:

```text
1. calcular e

2. calcular J

3. construir H = JᵀΩJ

4. construir g = JᵀΩe

5. resolver HΔθ = -g

6. actualizar θ ← θ + Δθ
```

Después se repite el proceso con la nueva estimación.

---

### 5.6.25. Levenberg-Marquardt

Levenberg-Marquardt añade amortiguación:

$$
(H+\lambda I)
\Delta\theta
=
-g
$$

Una variante utiliza:

$$
(H+\lambda\operatorname{diag}(H))
\Delta\theta
=
-g
$$

El parámetro:

$$
\lambda>0
$$

controla el tamaño y la estabilidad del paso.

---

### 5.6.26. Interpretación de \(\lambda\)

Cuando \(\lambda\) es pequeño:

```text
comportamiento parecido a Gauss-Newton
```

Cuando \(\lambda\) es grande:

```text
paso más conservador
comportamiento más cercano al descenso por gradiente
```

Levenberg-Marquardt combina rapidez cerca del mínimo y estabilidad lejos de él.

---

### 5.6.27. Paso aceptado

Después de calcular una actualización se evalúa el nuevo coste.

Si:

$$
F(\theta+\Delta\theta)
<
F(\theta)
$$

el paso puede aceptarse.

En Levenberg-Marquardt suele reducirse \(\lambda\) cuando el paso funciona.

```text
paso bueno
→ aceptar actualización
→ confiar más en el modelo local
→ disminuir damping
```

---

### 5.6.28. Paso rechazado

Si:

$$
F(\theta+\Delta\theta)
\geq
F(\theta)
$$

el paso puede rechazarse.

En ese caso se aumenta \(\lambda\) y se intenta una actualización más conservadora.

```text
paso malo
→ conservar estimación anterior
→ aumentar damping
→ calcular un paso menor
```

---

### 5.6.29. Región de confianza

Otra familia de métodos limita explícitamente el tamaño de la actualización:

$$
\lVert\Delta\theta\rVert
\leq
\Delta
$$

La aproximación local solo se considera fiable dentro de una región.

Si el modelo predice bien la reducción real, la región puede ampliarse.

Si predice mal, debe reducirse.

---

### 5.6.30. Importancia de la inicialización

Una buena inicialización puede:

- reducir el número de iteraciones;
- evitar mínimos incorrectos;
- mantener válidas las linealizaciones;
- mejorar el condicionamiento;
- evitar inversiones geométricas.

En SLAM, la odometría suele proporcionar una estimación inicial de la trayectoria.

---

### 5.6.31. Inicialización lejana

Si la estimación inicial está demasiado lejos:

- el jacobiano puede describir mal el problema;
- la actualización puede apuntar en una dirección equivocada;
- el coste puede aumentar;
- el método puede converger a otro mínimo;
- el proceso puede divergir.

La optimización no lineal no garantiza siempre encontrar el mínimo global.

---

### 5.6.32. Mínimo local

Un mínimo local cumple:

$$
F(\theta^*)
\leq
F(\theta)
$$

para puntos cercanos.

Sin embargo, puede existir otro punto más lejano con menor coste.

En funciones periódicas, como una sinusoide, pueden aparecer diferentes combinaciones de fase y frecuencia con ajustes similares.

---

### 5.6.33. Mínimo global

El mínimo global satisface:

$$
F(\theta^*)
\leq
F(\theta)
$$

para cualquier \(\theta\) del dominio.

En problemas grandes y no convexos, encontrarlo de manera garantizada puede ser muy difícil.

En SLAM se utilizan:

- buenas inicializaciones;
- cierres de ciclo validados;
- estrategias robustas;
- optimización incremental;
- métodos jerárquicos.

---

### 5.6.34. Convergencia

Se dice que el algoritmo converge cuando las estimaciones se estabilizan:

$$
\theta^{(t+1)}
\approx
\theta^{(t)}
$$

También puede comprobarse:

$$
F^{(t+1)}
\approx
F^{(t)}
$$

o:

$$
\nabla F(\theta^{(t)})
\approx0
$$

La convergencia numérica no garantiza que la solución sea físicamente correcta.

---

### 5.6.35. Criterios de parada

Un optimizador puede detenerse cuando se cumple alguno de estos criterios:

#### Cambio pequeño de parámetros

$$
\lVert\Delta\theta\rVert
<
\varepsilon_\theta
$$

#### Cambio pequeño de coste

$$
|F^{(t+1)}-F^{(t)}|
<
\varepsilon_F
$$

#### Gradiente pequeño

$$
\lVert g\rVert
<
\varepsilon_g
$$

#### Máximo de iteraciones

```text
t ≥ tmax
```

---

### 5.6.36. Coste por iteración

Una gráfica de:

$$
F^{(0)},F^{(1)},F^{(2)},\ldots
$$

permite observar el comportamiento del método.

Una secuencia típica es:

```text
reducción grande al principio

reducciones menores cerca del mínimo

estabilización final
```

La escala logarítmica puede ayudar cuando el coste disminuye varios órdenes de magnitud.

---

### 5.6.37. Oscilación

Una secuencia puede alternar entre regiones:

```text
izquierda del mínimo
derecha del mínimo
izquierda del mínimo
...
```

Puede deberse a:

- tasa de aprendizaje excesiva;
- damping insuficiente;
- mala escala;
- aproximación local deficiente.

Reducir el tamaño del paso puede estabilizarla.

---

### 5.6.38. Divergencia

Existe divergencia cuando:

- el coste crece repetidamente;
- los parámetros aumentan sin límite;
- aparecen valores no finitos;
- la curva se aleja de los datos;
- la actualización deja de ser físicamente válida.

El código debe detectar:

```text
NaN
infinito
matriz singular
coste creciente
parámetros fuera del dominio
```

---

### 5.6.39. Condicionamiento

Un sistema está mal condicionado cuando pequeñas variaciones en los datos producen cambios grandes en la solución.

Puede ocurrir si:

- dos parámetros tienen efectos casi iguales;
- las mediciones no observan alguna dirección;
- existen escalas muy diferentes;
- faltan priors;
- la geometría es degenerada.

El número de condición ayuda a detectarlo.

---

### 5.6.40. Escala de los parámetros

En un mismo problema pueden aparecer:

```text
metros
radianes
píxeles
segundos
```

Si las escalas son muy diferentes, el sistema puede estar mal equilibrado.

Las matrices de información y una parametrización adecuada ayudan a normalizar el efecto de cada componente.

---

### 5.6.41. Actualización de poses

Para parámetros euclídeos puede utilizarse:

$$
\theta_{\mathrm{nuevo}}
=
\theta+\Delta\theta
$$

Para una pose, especialmente en \(SE(2)\) o \(SE(3)\), es preferible una actualización mediante composición:

$$
x_{\mathrm{nuevo}}
=
x\oplus\Delta x
$$

o mediante una aplicación exponencial:

$$
T_{\mathrm{nuevo}}
=
\operatorname{Exp}(\Delta\xi)T
$$

---

### 5.6.42. Variedades y retractación

Las rotaciones no forman un espacio euclídeo ordinario.

Por ejemplo, sumar directamente ángulos o matrices de rotación puede producir representaciones inválidas.

Una retractación transforma un incremento local en una variable válida:

$$
x_{\mathrm{nuevo}}
=
\mathcal{R}_x(\Delta x)
$$

En \(SE(3)\), la exponencial de Lie es una elección habitual.

---

### 5.6.43. Priors dentro de la optimización

Un prior añade residuos absolutos:

$$
e_{\mathrm{prior}}(x)
$$

Durante cada iteración:

- se evalúa su residuo;
- se calcula su jacobiano;
- se añade al sistema lineal;
- se mantiene fijado el marco global.

Sin un anclaje suficiente, la Hessiana puede ser singular.

---

### 5.6.44. Errores comunes

#### Suponer que una única iteración es suficiente

La aproximación es local y debe recalcularse.

#### Confundir coste pequeño con modelo correcto

Un modelo inadecuado puede ajustar datos de forma engañosa.

#### Ignorar la inicialización

Un problema no convexo puede converger a otra solución.

#### Utilizar un paso demasiado grande

Puede aumentar el coste o provocar divergencia.

#### No comprobar el nuevo coste

Una actualización calculada no debe aceptarse automáticamente.

#### Resolver mediante inversa explícita

Es preferible resolver:

$$
H\Delta=-g
$$

sin calcular \(H^{-1}\) directamente.

#### Ignorar matrices singulares

Pueden indicar gauge, degeneración o falta de observabilidad.

#### Mezclar unidades sin ponderación

Metros y radianes necesitan escalas coherentes.

#### No normalizar ángulos

Pueden aparecer residuos discontinuos.

#### Confundir convergencia con mínimo global

El método puede detenerse en un mínimo local.

#### No guardar el historial

Sin el coste por iteración es difícil diagnosticar el comportamiento.

#### No limitar iteraciones

Un error numérico puede producir un bucle indefinido.

#### Recalcular mal el jacobiano

Debe evaluarse alrededor de la estimación actual.

#### Usar tolerancias demasiado estrictas

Puede desperdiciarse tiempo intentando mejorar cambios irrelevantes.

#### Usar tolerancias demasiado laxas

El algoritmo puede detenerse antes de obtener un ajuste adecuado.

---

### 5.6.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `06_optimizacion_iterativa.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/05_optimizacion/06_optimizacion_iterativa.py)

En este apartado no se construye un grafo de `NetworkX`. El script crea un problema de mínimos cuadrados no lineales que sirve como analogía visual de la optimización utilizada posteriormente en Graph SLAM.

El modelo ajustado es:

$$
\hat y(x;\theta)
=
a\sin(bx+c)+d
$$

con:

$$
\theta=
\begin{bmatrix}
a\\
b\\
c\\
d
\end{bmatrix}
$$

El proceso completo es:

```text
generar puntos con ruido
→ evaluar la curva inicial
→ calcular residuos
→ construir J, H y g
→ proponer una actualización amortiguada
→ aceptar o rechazar el paso
→ actualizar lambda
→ repetir hasta converger
```

Los datos deterministas y parámetros del optimizador son:

```python
    dtype=float,
)

PARAMETROS_INICIALES = np.array(
    [1.00, 1.00, 0.00, 0.70],
    dtype=float,
)

NUMERO_PUNTOS = 32
DOMINIO_X = (0.0, 6.0)
SIGMA_MEDICION = 0.10

LAMBDA_INICIAL = 1e-4
FACTOR_AUMENTO_LAMBDA = 10.0
LAMBDA_MINIMA = 1e-12
LAMBDA_MAXIMA = 1e12

MAXIMO_INTENTOS = 40
TOLERANCIA_PASO = 1e-7
TOLERANCIA_COSTE = 1e-10
TOLERANCIA_GRADIENTE = 1e-7


```

Los parámetros verdaderos son:

$$
\theta_{\mathrm{verdadera}}
=
\begin{bmatrix}
1.80\\
1.25\\
0.45\\
0.30
\end{bmatrix}
$$

La estimación inicial es:

$$
\theta^{(0)}
=
\begin{bmatrix}
1.00\\
1.00\\
0.00\\
0.70
\end{bmatrix}
$$

Se utilizan:

```text
32 puntos
dominio x ∈ [0, 6]
sigma de medición = 0.10
lambda inicial = 1e-4
máximo de intentos = 40
```

---

#### Validación de vectores

```python
def validar_vector(vector, nombre="vector", longitud=None):
    """Convierte un vector a float y valida dimensiones y valores finitos."""

    vector = np.asarray(vector, dtype=float)

    if vector.ndim != 1:
        raise ValueError(f"{nombre} debe ser un vector unidimensional.")
    if longitud is not None and vector.shape != (longitud,):
        raise ValueError(
            f"{nombre} debe contener exactamente {longitud} componentes."
        )
    if not np.all(np.isfinite(vector)):
        raise ValueError(f"{nombre} debe contener valores finitos.")

    return vector.copy()
```

La función convierte los datos a `float` y comprueba:

- que el resultado sea un vector unidimensional;
- que tenga la longitud esperada cuando se especifica;
- que no contenga valores `NaN`;
- que no contenga infinitos;
- que se devuelva una copia independiente.

---

#### Validación de parámetros

```python
def validar_parametros(parametros):
    """Valida los parámetros (amplitud, frecuencia, fase, desplazamiento)."""

    parametros = validar_vector(
        parametros,
        "parámetros",
        longitud=4,
    )

    amplitud, frecuencia, fase, desplazamiento = parametros

    if amplitud <= 0.0:
        raise ValueError("La amplitud debe ser positiva.")
    if frecuencia <= 0.0:
        raise ValueError("La frecuencia debe ser positiva.")
    if not np.isfinite(fase) or not np.isfinite(desplazamiento):
        raise ValueError("La fase y el desplazamiento deben ser finitos.")

    return parametros
```

Los cuatro parámetros representan:

```text
a:
amplitud

b:
frecuencia

c:
fase

d:
desplazamiento vertical
```

La amplitud y la frecuencia deben ser estrictamente positivas. La fase y el desplazamiento deben ser finitos.

---

#### Evaluación del modelo no lineal

```python
def evaluar_modelo(x, parametros):
    """Evalúa y = a sin(bx + c) + d."""

    x = validar_vector(x, "x")
    amplitud, frecuencia, fase, desplazamiento = validar_parametros(parametros)

    return (
        amplitud * np.sin(frecuencia * x + fase)
        + desplazamiento
    )
```

El modelo es:

$$
\hat y_k
=
a\sin(bx_k+c)+d
$$

La dependencia respecto a $b$ y $c$ es no lineal, por lo que no puede resolverse mediante una única ecuación lineal global.

---

#### Generación de puntos con ruido

```python
def generar_datos_ruidosos(
    numero_puntos=NUMERO_PUNTOS,
    dominio=DOMINIO_X,
    parametros_verdaderos=PARAMETROS_VERDADEROS,
):
    """Genera puntos reproducibles mediante una combinación determinista de ondas."""

    numero_puntos = int(numero_puntos)

    if numero_puntos < 8:
        raise ValueError("Se necesitan al menos ocho puntos.")
    if len(dominio) != 2:
        raise ValueError("El dominio debe contener un límite inferior y otro superior.")

    x_min, x_max = map(float, dominio)

    if not np.isfinite(x_min) or not np.isfinite(x_max) or x_min >= x_max:
        raise ValueError("El dominio debe ser finito y creciente.")

    x = np.linspace(x_min, x_max, numero_puntos, dtype=float)
    curva_verdadera = evaluar_modelo(x, parametros_verdaderos)

    ruido = (
        0.090 * np.sin(2.70 * x)
        + 0.045 * np.cos(5.10 * x)
        + 0.020 * np.sin(8.30 * x)
    )

    y = curva_verdadera + ruido
    sigmas = np.full(numero_puntos, SIGMA_MEDICION, dtype=float)

    return {
        "x": x,
        "y": y,
        "true_curve": curva_verdadera,
        "noise": ruido,
        "sigmas": sigmas,
    }
```

Los puntos se generan de forma reproducible.

La curva verdadera se evalúa con los parámetros conocidos y después se añade:

$$
n(x)
=
0.090\sin(2.70x)
+
0.045\cos(5.10x)
+
0.020\sin(8.30x)
$$

Por tanto:

$$
y_k
=
\hat y(x_k;\theta_{\mathrm{verdadera}})
+
n(x_k)
$$

El ruido no utiliza números aleatorios. Así, todas las ejecuciones producen exactamente los mismos puntos y resultados.

La función devuelve:

```text
x
y medido
curva verdadera
ruido añadido
desviaciones estándar
```

---

#### Cálculo de residuos

```python
def calcular_residuos(x, y, parametros):
    """Calcula e = y_medido - y_predicho."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")

    if x.shape != y.shape:
        raise ValueError("x e y deben tener la misma longitud.")

    return y - evaluar_modelo(x, parametros)
```

El residuo de cada punto es:

$$
e_k
=
y_k-\hat y(x_k;\theta)
$$

Un residuo positivo indica que el punto medido se encuentra por encima de la curva predicha.

Un residuo negativo indica que se encuentra por debajo.

---

#### Cálculo de pesos

```python
def calcular_pesos(sigmas):
    """Calcula pesos escalares inversamente proporcionales a la varianza."""

    sigmas = validar_vector(sigmas, "sigmas")

    if np.any(sigmas <= 0.0):
        raise ValueError("Todas las desviaciones estándar deben ser positivas.")

    return 1.0 / (sigmas**2)
```

Cada observación recibe:

$$
w_k
=
\frac{1}{\sigma_k^2}
$$

Como todas las desviaciones estándar son:

$$
\sigma_k=0.10
$$

los pesos utilizados son:

$$
w_k=100
$$

---

#### Función de coste

```python
def calcular_coste(residuos, pesos):
    """Calcula 1/2 sum_k w_k e_k²."""

    residuos = validar_vector(residuos, "residuos")
    pesos = validar_vector(pesos, "pesos")

    if residuos.shape != pesos.shape:
        raise ValueError("Los residuos y los pesos deben tener la misma longitud.")
    if np.any(pesos <= 0.0):
        raise ValueError("Los pesos deben ser positivos.")

    coste = 0.5 * float(np.sum(pesos * residuos**2))

    if coste < -1e-12:
        raise ValueError("El coste no puede ser negativo.")

    return max(coste, 0.0)
```

El script utiliza el coste:

$$
F(\theta)
=
\frac{1}{2}
\sum_k
w_ke_k^2
$$

El factor \(1/2\) simplifica las derivadas y no cambia la posición del mínimo.

Los costes principales son:


```text
coste inicial:
2753.255409952

coste final:
6.925793850

reducción:
2746.329616102
```

---

#### Jacobiano analítico

```python
def calcular_jacobiano_analitico(x, parametros):
    """Calcula el jacobiano de e = y - [a sin(bx+c) + d]."""

    x = validar_vector(x, "x")
    amplitud, frecuencia, fase, _ = validar_parametros(parametros)

    argumento = frecuencia * x + fase
    seno = np.sin(argumento)
    coseno = np.cos(argumento)

    return np.column_stack(
        [
            -seno,
            -amplitud * x * coseno,
            -amplitud * coseno,
            -np.ones_like(x),
        ]
    )
```

Para:

$$
e_k
=
y_k-
\left[
a\sin(bx_k+c)+d
\right]
$$

las derivadas son:

$$
\frac{\partial e_k}{\partial a}
=
-\sin(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial b}
=
-ax_k\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial c}
=
-a\cos(bx_k+c)
$$

$$
\frac{\partial e_k}{\partial d}
=
-1
$$

Cada fila del jacobiano corresponde a un punto y cada columna a un parámetro.

Con 32 puntos y cuatro parámetros:

$$
J\in\mathbb{R}^{32\times4}
$$

---

#### Jacobiano numérico

```python
def calcular_jacobiano_numerico(x, y, parametros, epsilon=1e-7):
    """Aproxima el jacobiano de los residuos mediante diferencias centrales."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")
    parametros = validar_parametros(parametros)
    epsilon = float(epsilon)

    if x.shape != y.shape:
        raise ValueError("x e y deben tener la misma longitud.")
    if not np.isfinite(epsilon) or epsilon <= 0.0:
        raise ValueError("epsilon debe ser positivo y finito.")

    jacobiano = np.zeros((x.size, parametros.size), dtype=float)

    for columna in range(parametros.size):
        positivos = parametros.copy()
        negativos = parametros.copy()
        positivos[columna] += epsilon
        negativos[columna] -= epsilon

        if columna in {0, 1} and negativos[columna] <= 0.0:
            raise ValueError(
                "epsilon es demasiado grande para amplitud o frecuencia."
            )

        residuos_positivos = calcular_residuos(x, y, positivos)
        residuos_negativos = calcular_residuos(x, y, negativos)

        jacobiano[:, columna] = (
            residuos_positivos - residuos_negativos
        ) / (2.0 * epsilon)

    return jacobiano
```

La derivada numérica utiliza diferencias centrales:

$$
J_{:,j}
\approx
\frac{
e(\theta+\varepsilon u_j)
-
e(\theta-\varepsilon u_j)
}{
2\varepsilon
}
$$

con:

```text
epsilon = 1e-7
```

Esta versión no se usa como jacobiano principal del optimizador. Se utiliza para comprobar que la expresión analítica es correcta.

---

#### Validación del jacobiano

```python
def validar_jacobiano(
    x,
    y,
    parametros,
    tolerancia_absoluta=2e-6,
    tolerancia_relativa=2e-6,
):
    """Compara el jacobiano analítico con uno calculado numéricamente."""

    analitico = calcular_jacobiano_analitico(x, parametros)
    numerico = calcular_jacobiano_numerico(x, y, parametros)

    error_maximo = float(np.max(np.abs(analitico - numerico)))

    if not np.allclose(
        analitico,
        numerico,
        atol=tolerancia_absoluta,
        rtol=tolerancia_relativa,
    ):
        raise ValueError(
            "El jacobiano analítico no coincide con el jacobiano numérico."
        )

    return error_maximo
```

La función compara:

```text
jacobiano analítico
jacobiano numérico
```

y exige coincidencia dentro de tolerancias absolutas y relativas.

La comprobación se realiza tanto con los parámetros iniciales como con los parámetros finales.

---

#### Construcción del sistema de Gauss-Newton

```python
def construir_sistema_gauss_newton(
    x,
    y,
    parametros,
    pesos,
):
    """Construye H = JᵀWJ y g = JᵀWe."""

    residuos = calcular_residuos(x, y, parametros)
    pesos = validar_vector(pesos, "pesos")

    if pesos.shape != residuos.shape:
        raise ValueError("Los pesos no coinciden con el número de residuos.")

    jacobiano = calcular_jacobiano_analitico(x, parametros)
    raiz_pesos = np.sqrt(pesos)

    jacobiano_ponderado = jacobiano * raiz_pesos[:, None]
    residuos_ponderados = residuos * raiz_pesos

    hessiana = jacobiano_ponderado.T @ jacobiano_ponderado
    gradiente = jacobiano_ponderado.T @ residuos_ponderados

    if not np.allclose(hessiana, hessiana.T, atol=1e-10):
        raise ValueError("La Hessiana aproximada debe ser simétrica.")

    singulares = np.linalg.svd(hessiana, compute_uv=False)
    positivos = singulares[singulares > 1e-14]
    condicion = (
        float(positivos[0] / positivos[-1])
        if positivos.size
        else float("inf")
    )

    return {
        "residuals": residuos,
        "jacobian": jacobiano,
        "weighted_jacobian": jacobiano_ponderado,
        "weighted_residuals": residuos_ponderados,
        "hessian": hessiana,
        "gradient": gradiente,
        "cost": calcular_coste(residuos, pesos),
        "gradient_norm": float(np.linalg.norm(gradiente)),
        "condition_number": condicion,
    }
```

Primero se ponderan los residuos y el jacobiano:

$$
J_w=W^{1/2}J
$$

$$
e_w=W^{1/2}e
$$

Después se construyen:

$$
H
=
J_w^TJ_w
=
J^TWJ
$$

$$
g
=
J_w^Te_w
=
J^TWe
$$

La función devuelve:

```text
residuos
jacobiano
jacobiano ponderado
residuos ponderados
Hessiana aproximada
gradiente
coste
norma del gradiente
número de condición
```

La Hessiana aproximada debe ser simétrica:

$$
H=H^T
$$

El número de condición permite detectar sistemas numéricamente delicados.

---

#### Resolución de la actualización amortiguada

```python
def resolver_actualizacion(
    hessiana,
    gradiente,
    amortiguacion,
):
    """Resuelve (H + lambda diag(H)) delta = -g sin invertir matrices."""

    hessiana = np.asarray(hessiana, dtype=float)
    gradiente = validar_vector(gradiente, "gradiente")
    amortiguacion = float(amortiguacion)

    if hessiana.shape != (gradiente.size, gradiente.size):
        raise ValueError("H y g tienen dimensiones incompatibles.")
    if not np.all(np.isfinite(hessiana)):
        raise ValueError("La Hessiana debe contener valores finitos.")
    if not np.isfinite(amortiguacion) or amortiguacion <= 0.0:
        raise ValueError("La amortiguación debe ser positiva y finita.")

    diagonal = np.maximum(np.diag(hessiana), 1e-12)
    sistema = hessiana + amortiguacion * np.diag(diagonal)

    try:
        incremento = np.linalg.solve(sistema, -gradiente)
    except np.linalg.LinAlgError as exc:
        raise ValueError("No se pudo resolver el sistema amortiguado.") from exc

    if not np.all(np.isfinite(incremento)):
        raise ValueError("La actualización contiene valores no finitos.")

    return {
        "delta": incremento,
        "damped_hessian": sistema,
        "diagonal": diagonal,
    }
```

Levenberg-Marquardt resuelve:

$$
\left(
H+\lambda\operatorname{diag}(H)
\right)
\Delta\theta
=
-g
$$

La implementación utiliza:

```python
np.linalg.solve(...)
```

y no calcula la inversa explícita de la matriz.

El término diagonal se limita inferiormente para evitar amortiguaciones nulas en componentes degeneradas.

---

#### Aplicación de la actualización

```python
def aplicar_actualizacion(parametros, incremento):
    """Suma un incremento y valida el nuevo vector de parámetros."""

    parametros = validar_parametros(parametros)
    incremento = validar_vector(
        incremento,
        "incremento",
        longitud=parametros.size,
    )

    candidato = parametros + incremento

    if candidato[0] <= 0.0 or candidato[1] <= 0.0:
        return None

    return validar_parametros(candidato)
```

La propuesta es:

$$
\theta_{\mathrm{candidata}}
=
\theta+\Delta\theta
$$

Si la amplitud o la frecuencia dejan de ser positivas, la propuesta se considera inválida y se rechaza.

---

#### Reducción predicha

```python
def calcular_reduccion_predicha(
    gradiente,
    hessiana,
    incremento,
):
    """Calcula la reducción del modelo cuadrático de Gauss-Newton."""

    gradiente = validar_vector(gradiente, "gradiente")
    incremento = validar_vector(
        incremento,
        "incremento",
        longitud=gradiente.size,
    )
    hessiana = np.asarray(hessiana, dtype=float)

    reduccion = -float(
        gradiente @ incremento
        + 0.5 * incremento @ hessiana @ incremento
    )

    return reduccion
```

El modelo cuadrático local predice una reducción:

$$
\Delta F_{\mathrm{pred}}
=
-
\left(
g^T\Delta\theta
+
\frac{1}{2}
\Delta\theta^TH\Delta\theta
\right)
$$

Esta cantidad se compara con la reducción real:

$$
\Delta F_{\mathrm{real}}
=
F(\theta)
-
F(\theta+\Delta\theta)
$$

---

#### Actualización del damping

```python
def actualizar_amortiguacion(
    amortiguacion,
    rho,
    aceptado,
):
    """Actualiza lambda: disminuye tras un buen paso y aumenta tras un rechazo."""

    amortiguacion = float(amortiguacion)
    rho = float(rho)

    if aceptado:
        factor = min(
            1.0,
            max(
                1.0 / 3.0,
                1.0 - (2.0 * rho - 1.0) ** 3,
            ),
        )
        nueva = amortiguacion * factor
    else:
        nueva = amortiguacion * FACTOR_AUMENTO_LAMBDA

    return float(np.clip(nueva, LAMBDA_MINIMA, LAMBDA_MAXIMA))
```

Se define:

$$
\rho
=
\frac{
\Delta F_{\mathrm{real}}
}{
\Delta F_{\mathrm{pred}}
}
$$

Si el paso es aceptado, \(\lambda\) disminuye o se mantiene.

Si el paso es rechazado:

$$
\lambda_{\mathrm{nueva}}
=
10\lambda
$$

El damping queda limitado al intervalo:

$$
10^{-12}
\leq
\lambda
\leq
10^{12}
$$

---

#### Criterios de convergencia

```python
def comprobar_convergencia(
    coste_anterior,
    coste_nuevo,
    norma_incremento,
    norma_gradiente,
):
    """Evalúa tres criterios de parada independientes."""

    cambio_coste = abs(float(coste_anterior) - float(coste_nuevo))

    return {
        "step": norma_incremento < TOLERANCIA_PASO,
        "cost": cambio_coste < TOLERANCIA_COSTE,
        "gradient": norma_gradiente < TOLERANCIA_GRADIENTE,
        "converged": (
            norma_incremento < TOLERANCIA_PASO
            or cambio_coste < TOLERANCIA_COSTE
            or norma_gradiente < TOLERANCIA_GRADIENTE
        ),
        "cost_change": cambio_coste,
    }
```

El algoritmo puede detenerse por cualquiera de estos criterios:

#### Paso pequeño

$$
\lVert\Delta\theta\rVert
<
10^{-7}
$$

#### Cambio de coste pequeño

$$
|F_{\mathrm{anterior}}-F_{\mathrm{nuevo}}|
<
10^{-10}
$$

#### Gradiente pequeño

$$
\lVert g\rVert
<
10^{-7}
$$

La función devuelve cada criterio por separado y una marca conjunta de convergencia.

---

#### Optimización completa con Levenberg-Marquardt

```python
def ejecutar_levenberg_marquardt(
    x,
    y,
    sigmas,
    parametros_iniciales=PARAMETROS_INICIALES,
    lambda_inicial=LAMBDA_INICIAL,
    maximo_intentos=MAXIMO_INTENTOS,
):
    """Ajusta la curva y conserva cada propuesta aceptada o rechazada."""

    x = validar_vector(x, "x")
    y = validar_vector(y, "y")
    sigmas = validar_vector(sigmas, "sigmas")
    parametros = validar_parametros(parametros_iniciales)

    if x.shape != y.shape or x.shape != sigmas.shape:
        raise ValueError("x, y y sigmas deben tener la misma longitud.")

    pesos = calcular_pesos(sigmas)
    amortiguacion = float(lambda_inicial)
    historial = []
    costes_aceptados = []

    sistema_inicial = construir_sistema_gauss_newton(
        x,
        y,
        parametros,
        pesos,
    )
    costes_aceptados.append(sistema_inicial["cost"])

    convergencia = {
        "converged": False,
        "step": False,
        "cost": False,
        "gradient": False,
        "cost_change": float("inf"),
    }

    for intento in range(int(maximo_intentos)):
        sistema = construir_sistema_gauss_newton(
            x,
            y,
            parametros,
            pesos,
        )
        solucion = resolver_actualizacion(
            sistema["hessian"],
            sistema["gradient"],
            amortiguacion,
        )

        incremento = solucion["delta"]
        norma_incremento = float(np.linalg.norm(incremento))
        candidato = aplicar_actualizacion(parametros, incremento)

        coste_actual = sistema["cost"]
        coste_candidato = float("inf")

        if candidato is not None:
            residuos_candidato = calcular_residuos(x, y, candidato)
            coste_candidato = calcular_coste(
                residuos_candidato,
                pesos,
            )

        reduccion_real = coste_actual - coste_candidato
        reduccion_predicha = calcular_reduccion_predicha(
            sistema["gradient"],
            sistema["hessian"],
            incremento,
        )

        rho = (
            reduccion_real / reduccion_predicha
            if reduccion_predicha > 0.0
            else float("-inf")
        )

        aceptado = bool(
            candidato is not None
            and np.isfinite(coste_candidato)
            and reduccion_real > 0.0
            and rho > 1e-4
        )

        lambda_siguiente = actualizar_amortiguacion(
            amortiguacion,
            rho,
            aceptado,
        )

        registro = {
            "trial": intento,
            "accepted": aceptado,
            "parameters": parametros.copy(),
            "candidate_parameters": (
                candidato.copy()
                if candidato is not None
                else None
            ),
            "cost": coste_actual,
            "candidate_cost": coste_candidato,
            "lambda": amortiguacion,
            "next_lambda": lambda_siguiente,
            "delta": incremento.copy(),
            "step_norm": norma_incremento,
            "gradient_norm": sistema["gradient_norm"],
            "condition_number": sistema["condition_number"],
            "predicted_reduction": reduccion_predicha,
            "actual_reduction": reduccion_real,
            "rho": rho,
        }

        if aceptado:
            convergencia = comprobar_convergencia(
                coste_actual,
                coste_candidato,
                norma_incremento,
                sistema["gradient_norm"],
            )
            parametros = candidato
            costes_aceptados.append(coste_candidato)
        else:
            convergencia = {
                "converged": False,
                "step": False,
                "cost": False,
                "gradient": False,
                "cost_change": 0.0,
            }

        registro["convergence"] = dict(convergencia)
        historial.append(registro)
        amortiguacion = lambda_siguiente

        if aceptado and convergencia["converged"]:
            break

    sistema_final = construir_sistema_gauss_newton(
        x,
        y,
        parametros,
        pesos,
    )

    return {
        "initial_parameters": validar_parametros(parametros_iniciales),
        "final_parameters": parametros,
        "weights": pesos,
        "history": historial,
        "accepted_costs": np.asarray(costes_aceptados, dtype=float),
        "initial_cost": float(costes_aceptados[0]),
        "final_cost": sistema_final["cost"],
        "final_residuals": sistema_final["residuals"],
        "final_jacobian": sistema_final["jacobian"],
        "final_hessian": sistema_final["hessian"],
        "final_gradient": sistema_final["gradient"],
        "final_gradient_norm": sistema_final["gradient_norm"],
        "final_condition_number": sistema_final["condition_number"],
        "final_lambda": amortiguacion,
        "convergence": convergencia,
    }
```

Esta función contiene el bucle iterativo principal.

En cada intento:

1. calcula \(e\), \(J\), \(H\) y \(g\);
2. resuelve la actualización amortiguada;
3. construye los parámetros candidatos;
4. calcula el coste candidato;
5. calcula la reducción real;
6. calcula la reducción predicha;
7. obtiene \(\rho\);
8. acepta o rechaza el paso;
9. actualiza \(\lambda\);
10. registra todas las magnitudes;
11. comprueba la convergencia.

Un paso se acepta cuando:

```text
el candidato es válido
el coste candidato es finito
la reducción real es positiva
rho > 1e-4
```

Cada registro conserva:

```text
número de intento
aceptación o rechazo
parámetros actuales
parámetros candidatos
coste actual
coste candidato
lambda actual
lambda siguiente
incremento
norma del paso
norma del gradiente
número de condición
reducción predicha
reducción real
rho
criterios de convergencia
```

La ejecución produce:


```text
intentos totales:
15

pasos aceptados:
11

pasos rechazados:
4

coste inicial:
2753.255409952

coste final:
6.925793850

lambda final:
5.80786899943e-05
```

Un paso rechazado representativo es:


```text
intento:
1

coste actual:
1459.785488793

coste candidato:
2525.562656312

lambda:
0.0001

lambda siguiente:
0.001

rho:
-0.735235463

resultado:
rechazado
```

Un paso aceptado representativo es:


```text
intento:
0

coste actual:
2753.255409952

coste candidato:
1459.785488793

lambda:
0.0001

lambda siguiente:
0.0001

rho:
0.491185408

resultado:
aceptado
```

---

#### Métricas del ajuste

```python
def calcular_metricas_ajuste(
    x,
    y,
    parametros,
    parametros_verdaderos,
):
    """Calcula RMSE, error máximo y distancia a los parámetros verdaderos."""

    residuos = calcular_residuos(x, y, parametros)
    parametros = validar_parametros(parametros)
    parametros_verdaderos = validar_parametros(parametros_verdaderos)

    return {
        "rmse": float(np.sqrt(np.mean(residuos**2))),
        "mae": float(np.mean(np.abs(residuos))),
        "max_abs_error": float(np.max(np.abs(residuos))),
        "parameter_error": float(
            np.linalg.norm(parametros - parametros_verdaderos)
        ),
    }
```

La función calcula:

#### RMSE

$$
\operatorname{RMSE}
=
\sqrt{
\frac{1}{m}
\sum_k e_k^2
}
$$

#### MAE

$$
\operatorname{MAE}
=
\frac{1}{m}
\sum_k |e_k|
$$

#### Error máximo

$$
e_{\max}
=
\max_k |e_k|
$$

#### Error de parámetros

$$
e_\theta
=
\left\lVert
\theta-\theta_{\mathrm{verdadera}}
\right\rVert_2
$$

Los resultados son:

| Métrica | Inicial | Final |
|---|---:|---:|
| RMSE | `1.311786809` | `0.065792258` |
| MAE | `1.152179779` | `0.055155711` |
| Error máximo | `2.064035002` | `0.139887670` |
| Error de parámetros | `1.031988372` | `0.039155167` |

---

#### Creación de un estado didáctico

```python
def crear_estado_animacion(
    *,
    phase,
    message,
    data,
    optimization,
    visible_points=None,
    current_parameters=None,
    candidate_parameters=None,
    visible_history_count=0,
    show_true_curve=False,
    show_initial_curve=False,
    show_current_curve=False,
    show_candidate_curve=False,
    show_final_curve=False,
    show_residuals=False,
    show_cost_history=False,
    show_linearization=False,
    show_damping=False,
    show_connections=False,
    accepted=None,
    trial=None,
):
    """Crea un fotograma independiente con todos los datos necesarios."""

    if visible_points is None:
        visible_points = data["x"].size
    if current_parameters is None:
        current_parameters = optimization["initial_parameters"]

    current_parameters = validar_parametros(current_parameters)
    candidate_curve = None

    if candidate_parameters is not None:
        candidate_parameters = validar_parametros(candidate_parameters)
        candidate_curve = evaluar_modelo(
            data["x"],
            candidate_parameters,
        )

    current_curve = evaluar_modelo(
        data["x"],
        current_parameters,
    )

    current_residuals = data["y"] - current_curve
    current_cost = calcular_coste(
        current_residuals,
        optimization["weights"],
    )

    record = None
    if trial is not None and 0 <= trial < len(optimization["history"]):
        record = optimization["history"][trial]

    return {
        "phase": phase,
        "message": message,
        "x_values": _serializar_vector(data["x"]),
        "y_values": _serializar_vector(data["y"]),
        "true_curve": _serializar_vector(data["true_curve"]),
        "initial_curve": _serializar_vector(
            evaluar_modelo(
                data["x"],
                optimization["initial_parameters"],
            )
        ),
        "current_curve": _serializar_vector(current_curve),
        "candidate_curve": (
            _serializar_vector(candidate_curve)
            if candidate_curve is not None
            else None
        ),
        "final_curve": _serializar_vector(
            evaluar_modelo(
                data["x"],
                optimization["final_parameters"],
            )
        ),
        "true_parameters": _serializar_vector(PARAMETROS_VERDADEROS),
        "initial_parameters": _serializar_vector(
            optimization["initial_parameters"]
        ),
        "current_parameters": _serializar_vector(current_parameters),
        "candidate_parameters": (
            _serializar_vector(candidate_parameters)
            if candidate_parameters is not None
            else None
        ),
        "final_parameters": _serializar_vector(
            optimization["final_parameters"]
        ),
        "current_residuals": _serializar_vector(current_residuals),
        "initial_cost": float(optimization["initial_cost"]),
        "current_cost": float(current_cost),
        "final_cost": float(optimization["final_cost"]),
        "accepted_costs": _serializar_vector(
            optimization["accepted_costs"]
        ),
        "history": _serializar_historial(optimization["history"]),
        "visible_history_count": int(visible_history_count),
        "visible_points": int(visible_points),
        "show_true_curve": bool(show_true_curve),
        "show_initial_curve": bool(show_initial_curve),
        "show_current_curve": bool(show_current_curve),
        "show_candidate_curve": bool(show_candidate_curve),
        "show_final_curve": bool(show_final_curve),
        "show_residuals": bool(show_residuals),
        "show_cost_history": bool(show_cost_history),
        "show_linearization": bool(show_linearization),
        "show_damping": bool(show_damping),
        "show_connections": bool(show_connections),
        "accepted": accepted,
        "trial": trial,
        "lambda": (
            float(record["lambda"])
            if record is not None
            else float(LAMBDA_INICIAL)
        ),
        "next_lambda": (
            float(record["next_lambda"])
            if record is not None
            else float(LAMBDA_INICIAL)
        ),
        "step_norm": (
            float(record["step_norm"])
            if record is not None
            else 0.0
        ),
        "gradient_norm": (
            float(record["gradient_norm"])
            if record is not None
            else 0.0
        ),
        "condition_number": (
            float(record["condition_number"])
            if record is not None
            else 0.0
        ),
        "rho": (
            float(record["rho"])
            if record is not None
            else 0.0
        ),
        "candidate_cost": (
            float(record["candidate_cost"])
            if record is not None
            else float(current_cost)
        ),
        "actual_reduction": (
            float(record["actual_reduction"])
            if record is not None
            else 0.0
        ),
        "predicted_reduction": (
            float(record["predicted_reduction"])
            if record is not None
            else 0.0
        ),
        "final_metrics": calcular_metricas_ajuste(
            data["x"],
            data["y"],
            optimization["final_parameters"],
            PARAMETROS_VERDADEROS,
        ),
        "initial_metrics": calcular_metricas_ajuste(
            data["x"],
            data["y"],
            optimization["initial_parameters"],
            PARAMETROS_VERDADEROS,
        ),
    }
```

El script principal prepara estados independientes con:

```text
puntos visibles
curva verdadera
curva inicial
curva actual
curva candidata
curva final
residuos
historial de costes
lambda
norma del paso
norma del gradiente
número de condición
rho
reducción real y predicha
métricas iniciales y finales
```

Esta función únicamente organiza los resultados calculados. No contiene el código encargado de dibujarlos.

---

#### Secuencia completa de estados

```python
def crear_estados_animacion(data, optimization):
    """Crea una secuencia didáctica completa para el apartado 5.6."""

    states = []

    def add(phase, message, repeat=1, **kwargs):
        for _ in range(repeat):
            states.append(
                crear_estado_animacion(
                    phase=phase,
                    message=message,
                    data=data,
                    optimization=optimization,
                    **kwargs,
                )
            )

    add(
        "introduction",
        "Los modelos no lineales se ajustan mediante aproximaciones locales sucesivas.",
        repeat=3,
        visible_points=0,
    )

    add(
        "true_model",
        "La curva verdadera solo se utiliza para generar y validar el ejemplo.",
        repeat=3,
        visible_points=0,
        show_true_curve=True,
    )

    for count in [4, 8, 12, 18, 24, data["x"].size]:
        add(
            "measurements",
            "Se incorporan mediciones con ruido determinista.",
            visible_points=count,
            show_true_curve=True,
        )

    add(
        "initial_curve",
        "La estimación inicial no explica correctamente los puntos medidos.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
    )

    add(
        "initial_residuals",
        "Los segmentos verticales representan los residuos de la estimación actual.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_residuals=True,
        show_cost_history=True,
    )

    add(
        "linearization",
        "Se linealizan los residuos y se construyen J, H=JᵀWJ y g=JᵀWe.",
        repeat=3,
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
    )

    current_parameters = optimization["initial_parameters"].copy()
    visible_history = 0

    for trial, record in enumerate(optimization["history"]):
        candidate = record["candidate_parameters"]

        add(
            "proposal",
            "Levenberg-Marquardt propone una actualización amortiguada.",
            current_parameters=current_parameters,
            candidate_parameters=candidate,
            visible_history_count=visible_history,
            show_true_curve=True,
            show_initial_curve=True,
            show_current_curve=True,
            show_candidate_curve=candidate is not None,
            show_residuals=True,
            show_cost_history=True,
            show_linearization=True,
            show_damping=True,
            accepted=None,
            trial=trial,
        )

        visible_history = trial + 1

        if record["accepted"]:
            add(
                "accepted",
                "El coste disminuye: el paso se acepta y lambda se reduce.",
                current_parameters=current_parameters,
                candidate_parameters=candidate,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_candidate_curve=True,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=True,
                trial=trial,
            )

            current_parameters = candidate.copy()

            add(
                "updated",
                "La curva aceptada se convierte en la nueva estimación.",
                current_parameters=current_parameters,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=True,
                trial=trial,
            )
        else:
            add(
                "rejected",
                "El coste aumentaría: el paso se rechaza y lambda se incrementa.",
                repeat=2,
                current_parameters=current_parameters,
                candidate_parameters=candidate,
                visible_history_count=visible_history,
                show_true_curve=True,
                show_initial_curve=True,
                show_current_curve=True,
                show_candidate_curve=candidate is not None,
                show_residuals=True,
                show_cost_history=True,
                show_linearization=True,
                show_damping=True,
                accepted=False,
                trial=trial,
            )

    add(
        "convergence",
        "Las actualizaciones ya son pequeñas y el coste se ha estabilizado.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    add(
        "connections",
        "La misma estructura iterativa aparece en Gauss-Newton, LM y Graph SLAM.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        show_connections=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    add(
        "summary",
        "Linealizar, resolver, actualizar y repetir transforma el ajuste no lineal.",
        repeat=4,
        current_parameters=optimization["final_parameters"],
        visible_history_count=len(optimization["history"]),
        show_true_curve=True,
        show_initial_curve=True,
        show_current_curve=True,
        show_final_curve=True,
        show_residuals=True,
        show_cost_history=True,
        show_linearization=True,
        show_damping=True,
        show_connections=True,
        accepted=True,
        trial=len(optimization["history"]) - 1,
    )

    for index, state in enumerate(states, start=1):
        state["step"] = index
        state["total_steps"] = len(states)

    return states
```

La secuencia didáctica muestra:

1. introducción al problema no lineal;
2. curva verdadera;
3. aparición progresiva de los puntos;
4. curva inicial;
5. residuos iniciales;
6. linealización;
7. propuesta de cada actualización;
8. aceptación de pasos útiles;
9. rechazo de pasos perjudiciales;
10. actualización del damping;
11. convergencia;
12. conexión con Gauss-Newton, Levenberg-Marquardt y Graph SLAM;
13. resumen final.

El resultado contiene:


```text
78 estados
```

---

#### Validación del descenso del coste

```python
def validar_descenso_coste(optimization):
    """Comprueba que los costes aceptados sean monótonos no crecientes."""

    accepted_costs = validar_vector(
        optimization["accepted_costs"],
        "costes aceptados",
    )

    if accepted_costs.size < 2:
        raise ValueError("Debe existir al menos una actualización aceptada.")

    differences = np.diff(accepted_costs)

    if np.any(differences > 1e-9):
        raise ValueError("Un paso aceptado aumentó el coste.")

    return differences
```

Los costes de los pasos aceptados deben cumplir:

$$
F^{(t+1)}
\leq
F^{(t)}
$$

Los candidatos rechazados pueden tener un coste mayor, pero nunca sustituyen a la estimación actual.

---

#### Validación completa

```python
def validar_resultados(data, optimization, states):
    """Ejecuta comprobaciones matemáticas, numéricas y didácticas."""

    x = validar_vector(data["x"], "x")
    y = validar_vector(data["y"], "y")
    sigmas = validar_vector(data["sigmas"], "sigmas")

    if x.shape != y.shape or x.shape != sigmas.shape:
        raise ValueError("Los datos del ejemplo no tienen dimensiones coherentes.")

    validar_jacobiano(
        x,
        y,
        optimization["initial_parameters"],
    )
    validar_jacobiano(
        x,
        y,
        optimization["final_parameters"],
    )

    validar_descenso_coste(optimization)

    if optimization["final_cost"] >= optimization["initial_cost"]:
        raise ValueError("El coste final debe ser menor que el coste inicial.")

    if not np.all(np.isfinite(optimization["final_parameters"])):
        raise ValueError("Los parámetros finales deben ser finitos.")

    initial_metrics = calcular_metricas_ajuste(
        x,
        y,
        optimization["initial_parameters"],
        PARAMETROS_VERDADEROS,
    )
    final_metrics = calcular_metricas_ajuste(
        x,
        y,
        optimization["final_parameters"],
        PARAMETROS_VERDADEROS,
    )

    if final_metrics["rmse"] >= initial_metrics["rmse"]:
        raise ValueError("El RMSE final debe ser menor que el inicial.")
    if final_metrics["parameter_error"] >= initial_metrics["parameter_error"]:
        raise ValueError(
            "Los parámetros finales deben acercarse a los parámetros verdaderos."
        )

    rejected = [
        record
        for record in optimization["history"]
        if not record["accepted"]
    ]
    accepted = [
        record
        for record in optimization["history"]
        if record["accepted"]
    ]

    if not rejected:
        raise ValueError(
            "La demostración debe contener al menos un paso rechazado."
        )
    if not accepted:
        raise ValueError(
            "La demostración debe contener al menos un paso aceptado."
        )

    for record in rejected:
        if record["next_lambda"] <= record["lambda"]:
            raise ValueError("lambda debe aumentar tras un rechazo.")

    for record in accepted:
        if record["next_lambda"] > record["lambda"] * 1.000001:
            raise ValueError("lambda no debe aumentar tras un paso aceptado.")

    if len(states) < 60:
        raise ValueError("La demostración debe contener al menos sesenta estados.")
    if states[-1].get("phase") != "summary":
        raise ValueError("El último estado debe ser el resumen final.")
    if not states[-1].get("show_final_curve"):
        raise ValueError("La imagen final debe mostrar la curva ajustada.")
    if not states[-1].get("show_cost_history"):
        raise ValueError("La imagen final debe mostrar el historial de coste.")

    return {
        "initial_metrics": initial_metrics,
        "final_metrics": final_metrics,
        "accepted_steps": len(accepted),
        "rejected_steps": len(rejected),
    }
```

La validación comprueba:

- coherencia de dimensiones;
- valores finitos;
- jacobiano analítico frente al numérico;
- descenso monótono de los costes aceptados;
- coste final menor que el inicial;
- parámetros finales finitos;
- RMSE final menor;
- parámetros más próximos a los verdaderos;
- existencia de pasos aceptados;
- existencia de pasos rechazados;
- aumento de \(\lambda\) después de un rechazo;
- no aumento de \(\lambda\) después de un paso aceptado;
- al menos sesenta estados;
- presencia de la curva final;
- presencia del historial de coste.

Los parámetros obtenidos son:


$$
\theta_{\mathrm{final}}
=
\begin{bmatrix}
1.808920\\
1.241056\\
0.484508\\
0.313520
\end{bmatrix}
$$

La comparación completa es:

| Parámetro | Verdadero | Inicial | Final |
|---|---:|---:|---:|
| $a$ | `1.800000` | `1.000000` | `1.808920` |
| $b$ | `1.250000` | `1.000000` | `1.241056` |
| $c$ | `0.450000` | `0.000000` | `0.484508` |
| $d$ | `0.300000` | `0.700000` | `0.313520` |

La idea central del código es:

```text
un problema no lineal
se resuelve mediante aproximaciones locales

cada intento propone una curva candidata

los pasos que reducen el coste se aceptan

los pasos perjudiciales se rechazan

el damping regula la confianza
en la aproximación de Gauss-Newton
```

---

### 5.6.46. Resultado visual

![Optimización no lineal iterativa](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/05_optimizacion/06_optimizacion_iterativa.png)

La imagen final resume todo el ajuste no lineal.

En el panel principal aparecen:

- los 32 puntos con ruido;
- la curva verdadera utilizada para generar el ejemplo;
- la curva inicial;
- la curva final ajustada;
- los residuos finales;
- los parámetros verdaderos, iniciales y finales.

La curva inicial no explica correctamente las mediciones:

```text
coste inicial:
2753.255409952
```

Después de la optimización:

```text
coste final:
6.925793850
```

La curva final queda muy próxima a la curva verdadera y atraviesa de forma coherente la nube de puntos.

El panel de coste muestra todos los intentos de Levenberg-Marquardt.

Los pasos aceptados aparecen como reducciones válidas del coste. Los pasos rechazados muestran propuestas que no sustituyeron a la estimación actual.

La demostración contiene:

```text
15 intentos

11 pasos aceptados

4 pasos rechazados
```

El panel de diagnóstico muestra la evolución de:

```text
lambda
norma del incremento
norma del gradiente
número de condición
rho
```

La figura refuerza que la solución no se obtiene de una sola vez:

```text
curva inicial
→ propuesta
→ evaluación
→ aceptación o rechazo
→ nueva linealización
→ curva final
```

La parte final conecta el ajuste de cuatro parámetros con Graph SLAM:

```text
ajuste de curva:
pocos parámetros y muchos puntos

Graph SLAM:
muchas poses, landmarks y restricciones

estructura matemática:
residuos
jacobianos
Hessiana aproximada
actualizaciones iterativas
```

---

### 5.6.47. Vídeo o demostración visual

[06_optimizacion_iterativa.webm](https://github.com/user-attachments/assets/b33b0ae9-0c56-4b8d-b2fa-64b6da17b31f)

El vídeo recoge la demostración completa desde la generación de los datos hasta la convergencia de Levenberg-Marquardt.

La secuencia comienza mostrando la curva verdadera:

$$
y
=
1.8\sin(1.25x+0.45)+0.30
$$

Después aparecen progresivamente los 32 puntos con ruido determinista.

A continuación se muestra la estimación inicial:

$$
y
=
1.0\sin(1.0x+0.0)+0.70
$$

La curva inicial produce residuos grandes y un coste:

$$
F^{(0)}
=
2753.255409952
$$

La animación muestra entonces:

1. los residuos verticales;
2. el vector de errores;
3. el jacobiano;
4. la Hessiana aproximada;
5. el gradiente;
6. la actualización amortiguada;
7. la curva candidata;
8. el coste candidato;
9. la relación \(\rho\);
10. la decisión de aceptar o rechazar;
11. la actualización de \(\lambda\);
12. la siguiente linealización.

Cuando un paso reduce el coste:

```text
se acepta la curva candidata

la curva candidata se convierte
en la nueva estimación

lambda disminuye o se mantiene
```

Cuando un paso empeora el ajuste:

```text
se rechaza la curva candidata

la estimación anterior se conserva

lambda aumenta

el siguiente paso será más conservador
```

El vídeo incluye los:

```text
15 intentos
11 pasos aceptados
4 pasos rechazados
```

Mientras la curva se desplaza, la gráfica del coste se actualiza de forma simultánea.

El proceso matemático repetido es:

$$
\theta^{(t)}
\rightarrow
e^{(t)}
\rightarrow
J^{(t)}
\rightarrow
H^{(t)},g^{(t)}
\rightarrow
\Delta\theta^{(t)}
\rightarrow
\theta_{\mathrm{candidata}}
$$

El paso se acepta solo cuando la reducción real es positiva y la aproximación local resulta suficientemente fiable.

La secuencia termina con:

$$
\theta_{\mathrm{final}}
=
\begin{bmatrix}
1.808920\\
1.241056\\
0.484508\\
0.313520
\end{bmatrix}
$$

y:

$$
F_{\mathrm{final}}
=
6.925793850
$$

La comparación final es:

```text
curva inicial:
residuos grandes
coste alto
parámetros alejados

curva final:
residuos pequeños
coste bajo
parámetros próximos a los verdaderos
```

El vídeo termina conectando la demostración con SLAM:

```text
en el ajuste de curva
se actualizan cuatro parámetros

en Graph SLAM
se actualizan muchas poses y landmarks

en ambos casos:
linealizar
resolver
actualizar
evaluar
repetir
```

---

### 5.6.48. Resumen rápido

- Muchos problemas de SLAM son no lineales.
- Las rotaciones y composiciones de poses introducen no linealidad.
- Las proyecciones de cámara también son no lineales.
- Un optimizador parte de una estimación inicial.
- Cada iteración calcula residuos y coste.
- El problema se linealiza alrededor de la estimación actual.
- La linealización utiliza una expansión de Taylor.
- El jacobiano mide la sensibilidad de los residuos.
- El coste linealizado es cuadrático en el incremento.
- Gauss-Newton utiliza \(J^T\Omega J\).
- El gradiente aproximado es \(J^T\Omega e\).
- La actualización resuelve un sistema lineal.
- No debe calcularse la inversa explícita de la Hessiana.
- Levenberg-Marquardt añade amortiguación.
- Un damping grande produce pasos conservadores.
- Un damping pequeño se aproxima a Gauss-Newton.
- Los pasos deben evaluarse antes de aceptarse.
- La inicialización influye en la convergencia.
- Una mala inicialización puede causar divergencia.
- Los problemas no convexos pueden tener mínimos locales.
- La convergencia no garantiza un mínimo global.
- El coste por iteración ayuda a diagnosticar el proceso.
- Un coste decreciente suele indicar progreso.
- Las oscilaciones pueden indicar pasos demasiado grandes.
- Una matriz singular puede indicar falta de observabilidad.
- Las escalas incoherentes empeoran el condicionamiento.
- Las poses deben actualizarse respetando su geometría.
- Las rotaciones requieren normalización o herramientas de Lie.
- Los priors ayudan a eliminar libertades globales.
- En Graph SLAM se recalculan residuos y jacobianos.
- Cada arista aporta bloques al sistema lineal.
- La solución se obtiene mediante correcciones sucesivas.
- Los criterios de parada evitan iteraciones innecesarias.
- Deben controlarse valores `NaN` e infinitos.
- El ajuste de curvas es una analogía visual de la optimización de grafos.

---

### 5.6.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [5.2. Variables, mediciones, predicciones y errores](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-predicciones-y-errores) | Define los residuos que se recalculan en cada iteración |
| [5.3. Funciones de coste y mínimos cuadrados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#53-funciones-de-coste-y-mínimos-cuadrados) | Define el objetivo que debe disminuir |
| [5.4. Incertidumbre, covarianza y matriz de información](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#54-incertidumbre-covarianza-y-matriz-de-información) | Introduce los pesos \(\Omega\) del sistema |
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | Elimina el gauge y evita una Hessiana singular |
| Descenso por gradiente | Utiliza únicamente la pendiente |
| Método de Newton | Utiliza gradiente y Hessiana |
| Gauss-Newton | Aproxima la Hessiana mediante \(J^T\Omega J\) |
| Levenberg-Marquardt | Añade amortiguación al sistema |
| Ajuste de curvas | Ejemplo visual de mínimos cuadrados no lineales |
| Bundle Adjustment | Optimiza poses de cámara y puntos 3D |
| Odometría visual | Requiere linealizar proyecciones y transformaciones |
| ICP | Ajusta transformaciones mediante iteraciones |
| Pose Graph SLAM | Optimiza simultáneamente muchas poses |
| Landmarks | Añaden variables y residuos no lineales |
| Cierres de ciclo | Introducen correcciones globales |
| [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam) | Repite linealización, resolución y actualización |

---

### 5.6.50. Siguiente lectura recomendada

Después de comprender la optimización iterativa, la continuidad natural es:

```text
residuos no lineales
→ linealización
→ jacobiano
→ sistema normal
→ incremento
→ actualización
→ nueva linealización
```

Las siguientes lecturas recomendadas son:

1. **Jacobianos de restricciones**  
   Para derivar cómo cambia cada residuo al modificar las variables.

2. **Gauss-Newton**  
   Para estudiar la construcción completa de \(H\) y \(g\).

3. **Levenberg-Marquardt**  
   Para controlar pasos inestables mediante amortiguación.

4. **Álgebras de Lie**  
   Para actualizar poses 2D y 3D respetando la geometría de las rotaciones.

5. [Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-graph-slam)  
   Para aplicar el ciclo iterativo a un grafo completo de poses y restricciones.

> **Idea de continuidad:**  
> La optimización no lineal convierte repetidamente un problema complejo en una aproximación lineal local. Cada solución parcial actualiza las variables, reduce el coste y prepara una nueva linealización más cercana al mínimo.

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
    click O "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal"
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
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | El prior añade un bloque local y elimina el gauge |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Cada iteración reconstruye o actualiza el sistema lineal |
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

## Bibliografía y enlaces de interés

- [Grisetti et al. — A Tutorial on Graph-Based SLAM](https://doi.org/10.1109/MITS.2010.939925) — Referencia clásica sobre formulación y optimización de SLAM mediante grafos de poses y restricciones.
- [GTSAM — Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) — Tutorial práctico sobre PoseSLAM, cierres de bucle, landmarks, factores y optimización.
- [GTSAM by Example — Pose2 SLAM](https://gtbook.github.io/gtsam-examples/Pose2SLAMExample.html) — Ejemplo completo de construcción y optimización de un Pose Graph SLAM 2D.
- [g2o — General Graph Optimization](https://github.com/RainerKuemmerle/g2o) — Biblioteca de optimización de grafos utilizada en problemas de SLAM y estimación.
- [Ceres Solver — Non-linear Least Squares](https://ceres-solver.org/nnls_tutorial.html) — Referencia adicional para optimización no lineal y funciones robustas.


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
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal"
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
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | Fija el marco global |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Explica linealización y actualización iterativa |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Explica por qué Graph SLAM puede escalar |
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
    click J "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa"
    click H "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal"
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
| [5.5. Priors y anclaje del grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#55-priors-y-anclaje-del-grafo) | Elimina la libertad de gauge |
| [5.6. Optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#56-optimizaci%C3%B3n-no-lineal) | Explica Gauss-Newton y Levenberg-Marquardt |
| [5.7. Jacobianos y estructura dispersa](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#57-jacobianos-y-estructura-dispersa) | Explica el sistema disperso |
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

<a id="continuacion-en-grafos-5"></a>

## ➡️ Continuación de la hoja

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- **6.3–6.6. Loop closure, landmarks, error pose-landmark y asociación de datos.**

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(6))
- **6.7–6.8. Funciones robustas y SLAM multi-robot.**
- **7. Herramientas, ejercicios y proyecto final.**
- **8. Resumen, códigos y conexiones.**

> **Siguiente lectura recomendada:**  
> [6.3. Loop closure o cierre de bucle](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#6-3-loop-closure-o-cierre-de-bucle)

---

[⬆️ Volver al índice de Grafos (4)](#indice-grafos-4)  
[⬅️ Volver a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))  
[⬅️ Volver a la página 2 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))  
[⬅️ Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
