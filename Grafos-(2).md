<a id="grafos-2"></a>

# Grafos (2)

> **Continuación:** esta página desarrolla **3.5–3.10 · Algoritmos avanzados**. El índice maestro está en [Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos).

## ⬅️ Páginas anteriores

- [Grafos — 1–3.4 · Fundamentos, representación y primeros algoritmos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

## ➡️ Páginas siguientes

- [Grafos-(3) — 4–5.2 · Robótica e inicio de optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(4) — 5.3–5.7 · Coste, incertidumbre y optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(5) — 6–6.3 · Introducción a Graph SLAM, pose graph y loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(6) — 6.4–6.7 · Landmarks, asociación de datos y robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(7) — 6.8–8.10 · Multi-robot, herramientas, ejercicios y Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

<a id="indice-grafos-2"></a>

## 📑 Índice de esta página

  - [3.5. Otros algoritmos de caminos mínimos](#3-5-otros-algoritmos-de-caminos-minimos)
  - [3.6. Árboles de expansión mínima: Prim y Kruskal](#3-6-arboles-de-expansion-minima-prim-y-kruskal)
  - [3.7. Union-Find y componentes conectadas](#3-7-union-find-y-componentes-conectadas)
  - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
  - [3.9. Flujo máximo y cortes mínimos](#3-9-flujo-maximo-y-cortes-minimos)
  - [3.10. Centralidad, PageRank y comunidades](#3-10-centralidad-pagerank-y-comunidades)

<a id="3-5-otros-algoritmos-de-caminos-minimos"></a>

## 3.5. Otros algoritmos de caminos mínimos

Dijkstra y A* resuelven una parte importante de los problemas de caminos mínimos, pero no cubren todos los casos.

Existen situaciones en las que:

- aparecen aristas con peso negativo;
- se necesita detectar si existe un ciclo negativo;
- interesa conocer la distancia mínima entre todos los pares de vértices;
- se quiere trabajar directamente con una matriz de distancias;
- no existe un único origen o un único destino;
- se necesita comparar distintos modelos de planificación global.

En este apartado se estudian dos algoritmos fundamentales:

1. **Bellman-Ford**, orientado a caminos mínimos desde un único origen y capaz de trabajar con pesos negativos;
2. **Floyd-Warshall**, orientado a calcular caminos mínimos entre todos los pares de vértices mediante programación dinámica.

> **Idea principal:**  
> La elección del algoritmo depende de la estructura del problema, del tipo de pesos y del número de consultas que se quieren resolver.

---

### 3.5.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC35["3.5. Otros algoritmos de caminos mínimos"]

    SEC3 --> SEC35

    SEC35 --> BF["Bellman-Ford"]
    SEC35 --> FW["Floyd-Warshall"]
    SEC35 --> NEG["Pesos y ciclos negativos"]
    SEC35 --> DP["Programación dinámica"]
    SEC35 --> COMP["Comparación de algoritmos"]
    SEC35 --> ROB["Aplicaciones en robótica"]
    SEC35 --> CODE["Código, imágenes y vídeo"]

    BF --> RELAX["Relajación repetida"]
    FW --> MAT["Matriz de distancias"]
    NEG --> DET["Detección de ciclos negativos"]
    DP --> INT["Vértices intermedios"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC35 section;
    class BF,FW,NEG,DP,COMP,ROB,CODE,RELAX,MAT,DET,INT item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC35 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#35-otros-algoritmos-de-caminos-mínimos" "Ir a 3.5. Otros algoritmos de caminos mínimos"
    click BF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#356-algoritmo-de-bellman-ford" "Ir a Bellman-Ford"
    click FW "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3516-algoritmo-de-floyd-warshall" "Ir a Floyd-Warshall"
    click NEG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3512-ciclos-negativos" "Ir a ciclos negativos"
    click DP "https://github.com/IvanCS-Chenfu/M-todos-Matem-todos/wiki/Grafos#3518-idea-de-programación-dinámica" "Ir a programación dinámica"
    click COMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3525-comparación-de-algoritmos-de-caminos-mínimos" "Ir a la comparación"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3526-aplicaciones-en-robótica" "Ir a aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3527-código-de-bellman-ford" "Ir al código"
```

---

### 3.5.2. Objetivo del apartado

El objetivo de este apartado es comprender cuándo conviene utilizar Bellman-Ford o Floyd-Warshall en lugar de Dijkstra o A*.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué ocurre cuando un grafo contiene pesos negativos?
- ¿Por qué Dijkstra no es adecuado en ese caso?
- ¿Cómo relaja Bellman-Ford todas las aristas?
- ¿Por qué se realizan hasta `|V| - 1` iteraciones?
- ¿Cómo se detecta un ciclo negativo?
- ¿Qué significa que el coste mínimo no esté bien definido?
- ¿Cómo calcula Floyd-Warshall las distancias entre todos los pares?
- ¿Qué representa el vértice intermedio `k`?
- ¿Cómo se actualiza una matriz de distancias?
- ¿Cómo se reconstruyen caminos con una matriz de siguientes o predecesores?
- ¿Qué complejidad temporal y espacial tiene cada algoritmo?
- ¿Qué algoritmo conviene utilizar en cada situación?
- ¿Cómo se aplican estos algoritmos a planificación global y robótica?

---

### 3.5.3. Clasificación general del problema

Los problemas de caminos mínimos pueden clasificarse según la consulta que se desea resolver.

| Tipo de problema | Descripción |
|---|---|
| Un origen, un destino | Camino mínimo entre dos vértices concretos |
| Un origen, todos los destinos | Distancias mínimas desde un origen |
| Todos los orígenes, todos los destinos | Distancias mínimas entre cada par |
| Pesos no negativos | Pueden utilizarse Dijkstra o A* |
| Pesos negativos sin ciclos negativos alcanzables | Puede utilizarse Bellman-Ford |
| Ciclos negativos alcanzables | Algunas distancias mínimas pueden no estar definidas |

Bellman-Ford resuelve principalmente:

```text
un origen → todos los destinos
```

Floyd-Warshall resuelve:

```text
todos los orígenes → todos los destinos
```

---

### 3.5.4. Recordatorio: coste de un camino

Sea un camino:

```text
v₀ → v₁ → v₂ → ... → vₖ
```

Su coste total es:

```text
w(v₀, v₁)
+ w(v₁, v₂)
+ ...
+ w(vₖ₋₁, vₖ)
```

Un camino mínimo es aquel cuya suma de pesos es menor que la de cualquier alternativa válida.

Cuando todos los pesos son no negativos, añadir más aristas nunca reduce el coste acumulado.

Con pesos negativos, una ruta más larga puede resultar más barata.

Ejemplo:

```text
A → B = 4
A → C = 7
C → B = -6
```

Camino directo:

```text
A → B = 4
```

Camino alternativo:

```text
A → C → B = 7 - 6 = 1
```

El camino con más aristas es el de menor coste.

---

### 3.5.5. Por qué son necesarios otros algoritmos

Dijkstra fija definitivamente la distancia del vértice pendiente con menor coste conocido.

Esta decisión es correcta cuando todos los pesos son no negativos.

Sin embargo, con una arista negativa puede aparecer posteriormente una ruta que reduzca una distancia ya considerada definitiva.

A* presenta el mismo problema si se aplica directamente con costes negativos.

Floyd-Warshall responde además a una necesidad diferente: calcular todas las distancias entre todos los pares sin ejecutar por separado una búsqueda completa para cada consulta.

Por tanto:

```text
Bellman-Ford → pesos negativos y un origen
Floyd-Warshall → todos los pares
```

---

### 3.5.6. Algoritmo de Bellman-Ford

Bellman-Ford calcula las distancias mínimas desde un origen hacia todos los vértices alcanzables.

Puede trabajar con:

- grafos dirigidos;
- grafos no dirigidos;
- pesos positivos;
- pesos iguales a cero;
- pesos negativos.

También puede detectar ciclos negativos alcanzables desde el origen.

El algoritmo no selecciona un único vértice mínimo en cada paso.

En su lugar, recorre repetidamente todas las aristas e intenta mejorar las distancias.

> **Idea principal:**  
> Bellman-Ford propaga las mejoras por el grafo mediante relajaciones sucesivas.

---

### 3.5.7. Inicialización de Bellman-Ford

Se mantienen dos estructuras principales:

```text
distancia[v]
predecesor[v]
```

Inicialmente:

```text
distancia[origen] = 0
distancia[resto] = ∞
predecesor[todos] = ninguno
```

Ejemplo:

| Vértice | Distancia inicial | Predecesor |
|---|---:|---|
| A | 0 | — |
| B | ∞ | — |
| C | ∞ | — |
| D | ∞ | — |

El origen es el único vértice alcanzable al principio.

---

### 3.5.8. Relajación de una arista

Para una arista dirigida:

```text
u → v
```

con peso:

```text
w(u, v)
```

se calcula:

```text
candidato = distancia[u] + w(u, v)
```

Si:

```text
candidato < distancia[v]
```

se actualiza:

```text
distancia[v] = candidato
predecesor[v] = u
```

Esta operación es la misma idea de relajación utilizada por Dijkstra y A*.

La diferencia está en el orden y en el número de veces que se examinan las aristas.

---

### 3.5.9. Por qué se repiten todas las aristas

Una mejora puede necesitar varias iteraciones para propagarse.

Supongamos:

```text
A → B → C → D
```

Si las aristas se recorren en un orden poco favorable, la mejora puede avanzar únicamente una posición durante cada pasada.

En el peor caso, un camino simple puede contener:

```text
|V| - 1
```

aristas.

Por eso Bellman-Ford realiza como máximo:

```text
|V| - 1
```

pasadas completas sobre las aristas.

Después de la iteración `i`, las distancias son correctas para los caminos mínimos que utilizan como máximo `i` aristas.

---

### 3.5.10. Pseudocódigo de Bellman-Ford

```text
BELLMAN_FORD(grafo, origen):

    para cada vértice v:
        distancia[v] = infinito
        predecesor[v] = ninguno

    distancia[origen] = 0

    repetir |V| - 1 veces:

        hubo_cambio = falso

        para cada arista (u, v, peso):

            si distancia[u] no es infinito
               y distancia[u] + peso < distancia[v]:

                distancia[v] = distancia[u] + peso
                predecesor[v] = u
                hubo_cambio = verdadero

        si no hubo_cambio:
            terminar anticipadamente

    para cada arista (u, v, peso):

        si distancia[u] + peso < distancia[v]:
            existe un ciclo negativo alcanzable

    devolver distancias y predecesores
```

La terminación anticipada evita iteraciones innecesarias cuando una pasada completa no produce ninguna mejora.

---

### 3.5.11. Ejemplo paso a paso de Bellman-Ford

Consideremos el grafo dirigido:

```text
A → B = 4
A → C = 5
B → C = -2
B → D = 6
C → D = 3
D → B = 1
```

Origen:

```text
A
```

#### Estado inicial

```text
A = 0
B = ∞
C = ∞
D = ∞
```

#### Primera pasada

Relajar `A → B`:

```text
0 + 4 < ∞
B = 4
```

Relajar `A → C`:

```text
0 + 5 < ∞
C = 5
```

Relajar `B → C`:

```text
4 - 2 = 2 < 5
C = 2
```

Relajar `B → D`:

```text
4 + 6 = 10
D = 10
```

Relajar `C → D`:

```text
2 + 3 = 5 < 10
D = 5
```

Resultado:

```text
A = 0
B = 4
C = 2
D = 5
```

Una nueva pasada puede comprobar que ya no existe ninguna mejora.

---

### 3.5.12. Ciclos negativos

Un ciclo negativo es un ciclo cuyo coste total es menor que cero.

Ejemplo:

```text
B → C = 2
C → D = -5
D → B = 1
```

Coste del ciclo:

```text
2 - 5 + 1 = -2
```

Cada vez que se recorre el ciclo, el coste disminuye en `2`.

Por tanto, no existe una distancia mínima finita hacia los vértices afectados:

```text
coste
coste - 2
coste - 4
coste - 6
...
```

El valor puede reducirse indefinidamente.

---

### 3.5.13. Detección de ciclos negativos

Después de realizar `|V| - 1` pasadas, Bellman-Ford recorre una vez más todas las aristas.

Si todavía puede relajarse alguna arista:

```text
distancia[u] + peso(u, v) < distancia[v]
```

existe un ciclo negativo alcanzable desde el origen.

Es importante distinguir:

- un ciclo negativo presente en cualquier parte del grafo;
- un ciclo negativo alcanzable desde el origen.

Si el ciclo se encuentra en una componente no alcanzable, no afecta a las distancias calculadas desde ese origen.

---

### 3.5.14. Reconstrucción de caminos en Bellman-Ford

Los predecesores se actualizan cada vez que mejora una distancia.

Ejemplo:

```text
predecesor[B] = A
predecesor[C] = B
predecesor[D] = C
```

Para reconstruir el camino hacia `D`:

```text
D ← C ← B ← A
```

Después se invierte:

```text
A → B → C → D
```

Si un vértice conserva distancia infinita, no es alcanzable desde el origen.

Si está afectado por un ciclo negativo alcanzable, no debe interpretarse su predecesor como un camino mínimo finito.

---

### 3.5.15. Complejidad de Bellman-Ford

Bellman-Ford realiza como máximo:

```text
|V| - 1
```

pasadas sobre todas las aristas.

Complejidad temporal:

```text
O(V · E)
```

Memoria:

```text
O(V)
```

sin contar la representación del grafo.

Comparado con Dijkstra, suele ser más lento.

Su ventaja es que admite pesos negativos y detecta ciclos negativos alcanzables.

---

### 3.5.16. Algoritmo de Floyd-Warshall

Floyd-Warshall calcula las distancias mínimas entre todos los pares de vértices.

El resultado es una matriz:

```text
distancia[i][j]
```

que contiene el coste mínimo desde `i` hasta `j`.

Puede trabajar con pesos negativos, siempre que no existan ciclos negativos que afecten a las rutas consideradas.

> **Idea principal:**  
> Floyd-Warshall mejora progresivamente una matriz permitiendo nuevos vértices intermedios.

---

### 3.5.17. Matriz inicial de distancias

Para un grafo con vértices:

```text
A, B, C, D
```

se crea una matriz.

Reglas iniciales:

```text
distancia[i][i] = 0
distancia[i][j] = peso(i, j) si existe arista
distancia[i][j] = ∞ si no existe conexión directa
```

Ejemplo:

| Desde / hasta | A | B | C | D |
|---|---:|---:|---:|---:|
| A | 0 | 3 | ∞ | 7 |
| B | 8 | 0 | 2 | ∞ |
| C | 5 | ∞ | 0 | 1 |
| D | 2 | ∞ | ∞ | 0 |

Esta matriz representa únicamente caminos directos y caminos vacíos desde un vértice hacia sí mismo.

---

### 3.5.18. Idea de programación dinámica

Floyd-Warshall considera progresivamente qué vértices pueden utilizarse como intermediarios.

Para cada vértice `k`, se pregunta:

```text
¿Es mejor ir de i a j directamente,
o pasar por k?
```

La actualización es:

```text
distancia[i][j] =
    min(
        distancia[i][j],
        distancia[i][k] + distancia[k][j]
    )
```

La primera opción conserva el mejor camino conocido.

La segunda construye una alternativa que pasa por `k`.

---

### 3.5.19. Significado del índice `k`

Supongamos que los vértices se ordenan:

```text
A, B, C, D
```

Después de procesar `k = B`, la matriz contiene las mejores distancias utilizando únicamente `A` y `B` como posibles intermediarios, según la formulación elegida.

Al avanzar:

```text
k = A
k = B
k = C
k = D
```

se permiten cada vez más vértices intermedios.

Al terminar, cualquier vértice puede formar parte del camino.

---

### 3.5.20. Pseudocódigo de Floyd-Warshall

```text
FLOYD_WARSHALL(matriz):

    distancia = copia de matriz

    para cada vértice k:
        para cada vértice i:
            para cada vértice j:

                alternativa =
                    distancia[i][k]
                    + distancia[k][j]

                si alternativa < distancia[i][j]:
                    distancia[i][j] = alternativa

    devolver distancia
```

Para reconstruir caminos, se mantiene además una matriz de siguientes o predecesores.

---

### 3.5.21. Ejemplo de actualización matricial

Supongamos:

```text
distancia[A][C] = ∞
distancia[A][B] = 3
distancia[B][C] = 2
```

Al permitir `B` como intermediario:

```text
distancia[A][B] + distancia[B][C]
= 3 + 2
= 5
```

Como:

```text
5 < ∞
```

se actualiza:

```text
distancia[A][C] = 5
```

La matriz registra ahora una ruta:

```text
A → B → C
```

aunque no exista una arista directa entre `A` y `C`.

---

### 3.5.22. Reconstrucción de caminos en Floyd-Warshall

La matriz de distancias solo indica el coste.

Para recuperar la secuencia de vértices puede almacenarse una matriz:

```text
siguiente[i][j]
```

Inicialmente:

```text
siguiente[i][j] = j
```

si existe una arista directa.

Cuando mejora una ruta pasando por `k`:

```text
siguiente[i][j] = siguiente[i][k]
```

Para reconstruir el camino:

```text
actual = origen

mientras actual != destino:
    actual = siguiente[actual][destino]
```

Así se obtiene la secuencia completa de vértices.

---

### 3.5.23. Detección de ciclos negativos con Floyd-Warshall

En ausencia de ciclos negativos:

```text
distancia[i][i] = 0
```

para todos los vértices.

Después del algoritmo, si aparece:

```text
distancia[i][i] < 0
```

existe un ciclo negativo alcanzable desde `i` y capaz de regresar a `i`.

Esto ocurre porque el algoritmo encuentra una ruta desde `i` hasta sí mismo con coste negativo.

Una matriz con diagonal negativa indica que algunas distancias mínimas no están bien definidas.

---

### 3.5.24. Complejidad de Floyd-Warshall

Floyd-Warshall utiliza tres bucles anidados sobre los vértices.

Complejidad temporal:

```text
O(V³)
```

Memoria:

```text
O(V²)
```

Ventajas:

- implementación compacta;
- calcula todos los pares;
- trabaja directamente con matrices;
- admite pesos negativos sin ciclos negativos problemáticos;
- permite responder rápidamente a muchas consultas posteriores.

Desventajas:

- consume mucha memoria en grafos grandes;
- procesa todos los pares aunque solo interese uno;
- puede resultar poco adecuado para grafos dispersos de gran tamaño.

---

### 3.5.25. Comparación de algoritmos de caminos mínimos

| Algoritmo | Consulta principal | Pesos negativos | Detecta ciclos negativos | Usa heurística | Complejidad típica |
|---|---|---|---|---|---|
| BFS | Un origen | No ponderado | No | No | `O(V + E)` |
| Dijkstra | Un origen | No | No | No | `O((V + E) log V)` |
| A* | Origen y objetivo | No en la implementación habitual | No | Sí | Depende de la heurística |
| Bellman-Ford | Un origen | Sí | Sí | No | `O(VE)` |
| Floyd-Warshall | Todos los pares | Sí | Sí mediante la diagonal | No | `O(V³)` |

#### Cuándo utilizar cada uno

```text
Grafo no ponderado
→ BFS

Pesos no negativos y un origen
→ Dijkstra

Pesos no negativos, un objetivo y heurística
→ A*

Pesos negativos y un origen
→ Bellman-Ford

Todos los pares y grafo pequeño o mediano
→ Floyd-Warshall
```

---

### 3.5.26. Aplicaciones en robótica

Bellman-Ford y Floyd-Warshall son menos frecuentes que Dijkstra o A* en planificación local de robots móviles, pero siguen teniendo aplicaciones importantes.

#### Bellman-Ford

Puede utilizarse cuando los pesos representan:

- recompensas transformadas en costes;
- correcciones negativas;
- diferencias de potencial;
- relaciones temporales;
- restricciones con incrementos y decrementos;
- grafos de planificación con acciones que compensan costes previos.

También es útil como herramienta de diagnóstico para detectar modelos inconsistentes representados mediante ciclos negativos.

#### Floyd-Warshall

Puede utilizarse en:

- mapas topológicos pequeños;
- tablas de distancias entre todas las habitaciones;
- planificación entre múltiples estaciones;
- robots que realizan muchas consultas sobre el mismo mapa;
- coordinación de flotas;
- asignación de tareas;
- selección de puntos de recarga;
- cálculo previo de costes entre puntos de interés.

Ejemplo:

```text
Mapa topológico fijo
    ↓
Floyd-Warshall calcula todas las distancias
    ↓
El robot consulta rápidamente cualquier par
```

---

### 3.5.27. Código de Bellman-Ford

El código completo del ejemplo se encuentra en:

- [Ver `05_1_bellman_ford.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/05_1_bellman_ford.py)

El script está guardado en:

```text
Grafos/03_algoritmos/05_1_bellman_ford.py
```

Este archivo se encarga de:

1. crear un grafo dirigido ponderado;
2. incluir pesos positivos y negativos;
3. conservar un orden explícito de relajación;
4. inicializar distancias y predecesores;
5. recorrer todas las aristas durante varias pasadas;
6. registrar cada relajación;
7. terminar anticipadamente cuando una pasada no produce mejoras;
8. realizar una pasada adicional para detectar ciclos negativos;
9. reconstruir el camino mínimo;
10. comparar el resultado con NetworkX.

En este apartado solo se muestra el código que crea el grafo y calcula Bellman-Ford. No se hace referencia al código encargado de dibujar o animar los estados.

#### Definición de las aristas

La función `obtener_aristas_bellman_ford()` devuelve las aristas en el mismo orden en el que serán relajadas:

```python
def obtener_aristas_bellman_ford():
    """
    Devuelve las aristas en el orden usado por Bellman-Ford.

    El orden es deliberadamente poco favorable: las aristas cercanas al
    destino aparecen antes que las cercanas al origen. Esto obliga a que
    las mejoras se propaguen durante varias pasadas y permite observar
    claramente la diferencia con Dijkstra y A*.
    """

    return [
        ("G", "I", 4),
        ("H", "I", 2),
        ("G", "H", -1),

        ("F", "H", 4),
        ("F", "G", 2),

        ("E", "G", 5),
        ("E", "F", -1),

        ("D", "F", 3),

        ("C", "E", 5),

        ("B", "F", 7),
        ("B", "E", 4),

        ("C", "B", -2),

        ("A", "D", 5),
        ("A", "C", 4),
        ("A", "B", 6),
    ]
```

Cada elemento tiene la forma:

```text
(origen, destino, peso)
```

El orden se ha elegido deliberadamente para que las aristas próximas al destino se examinen antes que las próximas al origen.

Esto obliga a que las mejoras se propaguen a través de varias pasadas y permite observar con claridad el comportamiento característico de Bellman-Ford.

El grafo contiene tres pesos negativos:

```text
G → H = -1
E → F = -1
C → B = -2
```

Estos pesos no forman un ciclo negativo en la ejecución predeterminada.

#### Creación del grafo

La función `crear_grafo_bellman_ford()` crea un grafo dirigido mediante `nx.DiGraph`:

```python
def crear_grafo_bellman_ford(
    incluir_ciclo_negativo=False,
):
    """
    Crea un grafo dirigido ponderado para estudiar Bellman-Ford.

    El caso predeterminado contiene pesos negativos, pero no un ciclo
    negativo. Si ``incluir_ciclo_negativo`` es verdadero, se añade la
    arista I→C con peso -5. Esa arista forma un ciclo negativo alcanzable
    desde A y permite probar la detección del algoritmo.
    """

    grafo = nx.DiGraph()

    aristas = obtener_aristas_bellman_ford()

    if incluir_ciclo_negativo:
        aristas = list(aristas) + [
            ("I", "C", -5),
        ]

    grafo.add_weighted_edges_from(aristas)

    # Se conserva el orden explícito porque Bellman-Ford depende de él
    # para la evolución intermedia, aunque no para el resultado final.
    grafo.graph["relaxation_edges"] = list(aristas)

    return grafo
```

La ejecución normal utiliza:

```python
incluir_ciclo_negativo = False
```

También existe un modo opcional:

```python
incluir_ciclo_negativo = True
```

que añade:

```text
I → C = -5
```

Esta arista crea un ciclo negativo alcanzable desde `A` y permite comprobar que el algoritmo lo detecta.

El orden de las aristas se guarda en:

```python
grafo.graph["relaxation_edges"]
```

Aunque el orden no modifica el resultado final cuando no existen ciclos negativos, sí modifica la evolución intermedia y el número de pasadas necesarias para propagar las mejoras.

#### Recuperación del orden de relajación

La función `obtener_orden_relajacion()` recupera el orden almacenado en el grafo:

```python
def obtener_orden_relajacion(grafo):
    """
    Recupera el orden explícito de relajación del grafo.
    """

    aristas = grafo.graph.get("relaxation_edges")

    if aristas is None:
        return [
            (
                origen,
                destino,
                datos.get("weight", 1),
            )
            for origen, destino, datos
            in grafo.edges(data=True)
        ]

    return list(aristas)
```

Si el grafo no contiene la lista explícita, la función genera una lista a partir de las aristas existentes.

#### Validación del origen y el destino

Antes de ejecutar el algoritmo se comprueba que ambos vértices pertenezcan al grafo:

```python
def validar_origen_y_destino(
    grafo,
    origen,
    destino,
):
    """
    Comprueba que origen y destino existan en el grafo.
    """

    if origen not in grafo:
        raise ValueError(
            f"El origen {origen!r} no existe en el grafo."
        )

    if destino not in grafo:
        raise ValueError(
            f"El destino {destino!r} no existe en el grafo."
        )
```

Esta validación evita iniciar el cálculo con identificadores inexistentes.

#### Registro de estados

La función `crear_estado_bellman_ford()` crea una copia independiente de cada estado:

```python
def crear_estado_bellman_ford(
    distances,
    predecessors,
    edge_order,
    message,
    iteration,
    max_iterations,
    pass_changes,
    processed_edges,
    phase,
    active_edge=None,
    active_edge_index=None,
    current_source=None,
    current_target=None,
    action=None,
    candidate=None,
    old_distance=None,
    edge_weight=None,
    final_path=None,
    final_distances=False,
    negative_cycle=False,
):
    """
    Crea una copia independiente del estado actual de Bellman-Ford.
    """

    return {
        "distances": dict(distances),
        "predecessors": dict(predecessors),
        "edge_order": list(edge_order),
        "active_edge": active_edge,
        "active_edge_index": active_edge_index,
        "current_source": current_source,
        "current_target": current_target,
        "action": action,
        "candidate": candidate,
        "old_distance": old_distance,
        "edge_weight": edge_weight,
        "final_path": list(final_path or []),
        "iteration": iteration,
        "max_iterations": max_iterations,
        "pass_changes": pass_changes,
        "processed_edges": processed_edges,
        "phase": phase,
        "final_distances": final_distances,
        "negative_cycle": negative_cycle,
        "message": message,
    }
```

Cada estado almacena:

| Campo | Información |
|---|---|
| `distances` | Mejor distancia conocida hacia cada vértice |
| `predecessors` | Predecesor actual de cada vértice |
| `edge_order` | Orden completo de relajación |
| `active_edge` | Arista examinada |
| `active_edge_index` | Posición de la arista en la pasada |
| `current_source` | Origen de la arista actual |
| `current_target` | Destino de la arista actual |
| `action` | Resultado de la operación |
| `candidate` | Distancia candidata |
| `old_distance` | Distancia anterior |
| `edge_weight` | Peso de la arista |
| `iteration` | Número de pasada |
| `pass_changes` | Mejoras acumuladas en la pasada |
| `processed_edges` | Aristas ya examinadas |
| `phase` | Fase del algoritmo |
| `negative_cycle` | Indica si se detectó un ciclo negativo |
| `final_path` | Camino mínimo reconstruido |
| `message` | Explicación del paso |

Las copias son necesarias porque las distancias y los predecesores continúan cambiando durante las siguientes relajaciones.

#### Reconstrucción del camino

La función `reconstruir_camino()` sigue la cadena de predecesores desde el destino hasta el origen:

```python
def reconstruir_camino(
    predecesores,
    origen,
    destino,
):
    """
    Reconstruye un camino siguiendo los predecesores hacia atrás.

    El conjunto ``visitados`` evita un bucle infinito si se llama por
    error después de detectar un ciclo en la cadena de predecesores.
    """

    if origen == destino:
        return [origen]

    if predecesores.get(destino) is None:
        return []

    camino_inverso = []
    visitados = set()
    actual = destino

    while actual is not None:
        if actual in visitados:
            return []

        visitados.add(actual)
        camino_inverso.append(actual)

        if actual == origen:
            break

        actual = predecesores.get(actual)

    if not camino_inverso or camino_inverso[-1] != origen:
        return []

    return list(reversed(camino_inverso))
```

Para el ejemplo, la cadena inversa es:

```text
I ← H ← G ← F ← E ← B ← C ← A
```

Al invertirla se obtiene:

```text
A → C → B → E → F → G → H → I
```

El conjunto `visitados` evita un bucle infinito si la cadena de predecesores contiene accidentalmente un ciclo.

#### Ejecución de Bellman-Ford paso a paso

La función principal es `ejecutar_bellman_ford_por_pasos()`:

```python
def ejecutar_bellman_ford_por_pasos(
    grafo,
    origen,
    destino,
):
    """
    Ejecuta Bellman-Ford y registra todas las relajaciones.

    Se realizan como máximo |V|-1 pasadas. Si una pasada completa no
    produce cambios, el algoritmo termina anticipadamente. Después se
    examinan nuevamente las aristas para detectar un ciclo negativo
    alcanzable desde el origen.
    """

    validar_origen_y_destino(
        grafo=grafo,
        origen=origen,
        destino=destino,
    )

    edge_order = obtener_orden_relajacion(grafo)
    max_iterations = grafo.number_of_nodes() - 1

    distances = {
        node: float("inf")
        for node in grafo.nodes()
    }

    predecessors = {
        node: None
        for node in grafo.nodes()
    }

    distances[origen] = 0

    states = []
    passes_completed = 0
    early_stop = False

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=(
                f"Inicialización: d({origen}) = 0 y el resto "
                "de distancias se establece a infinito."
            ),
            iteration=0,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=0,
            phase="initial",
        )
    )

    for iteration in range(1, max_iterations + 1):
        pass_changes = 0

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=(
                    f"Comienza la pasada {iteration}. "
                    "Todas las aristas se examinarán en orden."
                ),
                iteration=iteration,
                max_iterations=max_iterations,
                pass_changes=pass_changes,
                processed_edges=0,
                phase="relaxation",
            )
        )

        for edge_index, (origin, target, weight) in enumerate(edge_order):
            old_distance = distances[target]

            if distances[origin] == float("inf"):
                candidate = float("inf")
                action = "unreachable_source"
                message = (
                    f"No se relaja {origin}→{target}: "
                    f"{origin} todavía no es alcanzable."
                )
            else:
                candidate = distances[origin] + weight

                if candidate < old_distance:
                    distances[target] = candidate
                    predecessors[target] = origin
                    pass_changes += 1
                    action = "improvement"
                    message = (
                        f"Mejora para {target}: su distancia pasa de "
                        f"{old_distance} a {candidate} y su "
                        f"predecesor pasa a ser {origin}."
                    )
                else:
                    action = "no_improvement"
                    message = (
                        f"La arista {origin}→{target} propone "
                        f"{candidate}; no mejora la distancia actual "
                        f"de {target} ({old_distance})."
                    )

            states.append(
                crear_estado_bellman_ford(
                    distances=distances,
                    predecessors=predecessors,
                    edge_order=edge_order,
                    message=message,
                    iteration=iteration,
                    max_iterations=max_iterations,
                    pass_changes=pass_changes,
                    processed_edges=edge_index + 1,
                    phase="relaxation",
                    active_edge=(origin, target),
                    active_edge_index=edge_index,
                    current_source=origin,
                    current_target=target,
                    action=action,
                    candidate=candidate,
                    old_distance=old_distance,
                    edge_weight=weight,
                )
            )

        passes_completed = iteration

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=(
                    f"Finaliza la pasada {iteration} con "
                    f"{pass_changes} mejora(s)."
                ),
                iteration=iteration,
                max_iterations=max_iterations,
                pass_changes=pass_changes,
                processed_edges=len(edge_order),
                phase="relaxation",
            )
        )

        if pass_changes == 0:
            early_stop = True

            states.append(
                crear_estado_bellman_ford(
                    distances=distances,
                    predecessors=predecessors,
                    edge_order=edge_order,
                    message=(
                        "No se produjo ninguna mejora. Las distancias "
                        "han convergido y no son necesarias más pasadas."
                    ),
                    iteration=iteration,
                    max_iterations=max_iterations,
                    pass_changes=0,
                    processed_edges=len(edge_order),
                    phase="converged",
                )
            )
            break

    # Pasada adicional: no actualiza distancias, solo comprueba si alguna
    # arista todavía podría mejorar.
    negative_cycle = False
    negative_cycle_edge = None

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=(
                "Comienza la pasada adicional para comprobar si existe "
                "un ciclo negativo alcanzable desde el origen."
            ),
            iteration=passes_completed,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=0,
            phase="negative_cycle_check",
        )
    )

    for edge_index, (origin, target, weight) in enumerate(edge_order):
        old_distance = distances[target]

        if distances[origin] == float("inf"):
            candidate = float("inf")
            action = "unreachable_source"
            message = (
                f"{origin} no es alcanzable; la arista "
                f"{origin}→{target} no puede revelar una mejora."
            )
        else:
            candidate = distances[origin] + weight

            if candidate < old_distance:
                negative_cycle = True
                negative_cycle_edge = (origin, target)
                action = "negative_cycle"
                message = (
                    f"La arista {origin}→{target} todavía podría reducir "
                    f"d({target}) de {old_distance} a {candidate}. "
                    "Existe un ciclo negativo alcanzable."
                )
            else:
                action = "no_improvement"
                message = (
                    f"{origin}→{target} no produce una mejora adicional."
                )

        states.append(
            crear_estado_bellman_ford(
                distances=distances,
                predecessors=predecessors,
                edge_order=edge_order,
                message=message,
                iteration=passes_completed,
                max_iterations=max_iterations,
                pass_changes=0,
                processed_edges=edge_index + 1,
                phase="negative_cycle_check",
                active_edge=(origin, target),
                active_edge_index=edge_index,
                current_source=origin,
                current_target=target,
                action=action,
                candidate=candidate,
                old_distance=old_distance,
                edge_weight=weight,
                negative_cycle=negative_cycle,
            )
        )

        if negative_cycle:
            break

    if negative_cycle:
        path = []
        path_cost = None
        final_message = (
            "Bellman-Ford ha detectado un ciclo negativo alcanzable. "
            "Las distancias afectadas no tienen un mínimo finito."
        )
    else:
        path = reconstruir_camino(
            predecesores=predecessors,
            origen=origen,
            destino=destino,
        )
        path_cost = distances[destino]
        final_message = (
            "Bellman-Ford ha terminado sin detectar ciclos negativos. "
            f"Se resalta el camino mínimo desde {origen} hasta {destino}."
        )

    states.append(
        crear_estado_bellman_ford(
            distances=distances,
            predecessors=predecessors,
            edge_order=edge_order,
            message=final_message,
            iteration=passes_completed,
            max_iterations=max_iterations,
            pass_changes=0,
            processed_edges=len(edge_order),
            phase="finished",
            final_path=path,
            final_distances=not negative_cycle,
            negative_cycle=negative_cycle,
            active_edge=negative_cycle_edge,
            current_source=(
                negative_cycle_edge[0]
                if negative_cycle_edge
                else None
            ),
            current_target=(
                negative_cycle_edge[1]
                if negative_cycle_edge
                else None
            ),
        )
    )

    return {
        "states": states,
        "distances": distances,
        "predecessors": predecessors,
        "passes_completed": passes_completed,
        "early_stop": early_stop,
        "negative_cycle": negative_cycle,
        "negative_cycle_edge": negative_cycle_edge,
        "path": path,
        "path_cost": path_cost,
    }
```

La inicialización establece:

```python
distances[origen] = 0
```

y asigna infinito al resto de vértices:

```text
d(A) = 0
d(resto) = ∞
```

El número máximo de pasadas es:

```python
max_iterations = grafo.number_of_nodes() - 1
```

En cada pasada se examinan todas las aristas.

Para una arista:

```text
origen → destino
```

se calcula:

```python
candidate = distances[origin] + weight
```

Si:

```python
candidate < old_distance
```

se actualizan:

```python
distances[target] = candidate
predecessors[target] = origin
```

Cuando una pasada completa no produce ninguna mejora:

```python
if pass_changes == 0:
```

el algoritmo termina anticipadamente.

Después se realiza una pasada adicional sin modificar las distancias. Si alguna arista todavía puede mejorar un valor:

```python
candidate < old_distance
```

se detecta un ciclo negativo alcanzable.

#### Comprobación con NetworkX

La implementación manual se compara con `nx.single_source_bellman_ford`:

```python
def comprobar_con_networkx(
    grafo,
    origen,
    destino,
    resultado,
):
    """
    Compara la implementación manual con NetworkX.
    """

    try:
        distances_networkx, paths_networkx = (
            nx.single_source_bellman_ford(
                grafo,
                source=origen,
                weight="weight",
            )
        )

        networkx_negative_cycle = False
        networkx_path = paths_networkx.get(destino, [])
        networkx_cost = distances_networkx.get(
            destino,
            float("inf"),
        )

    except nx.NetworkXUnbounded:
        networkx_negative_cycle = True
        networkx_path = []
        networkx_cost = None
        distances_networkx = {}

    if resultado["negative_cycle"]:
        distances_match = networkx_negative_cycle
        path_match = networkx_negative_cycle
        cost_match = networkx_negative_cycle
    else:
        distances_match = all(
            resultado["distances"][node]
            == distances_networkx.get(node, float("inf"))
            for node in grafo.nodes()
        )
        path_match = resultado["path"] == networkx_path
        cost_match = resultado["path_cost"] == networkx_cost

    return {
        "negative_cycle_match": (
            resultado["negative_cycle"]
            == networkx_negative_cycle
        ),
        "distances_match": distances_match,
        "path_match": path_match,
        "cost_match": cost_match,
        "networkx_path": networkx_path,
        "networkx_cost": networkx_cost,
    }
```

La comprobación verifica:

- la detección de ciclos negativos;
- todas las distancias;
- el camino hacia el destino;
- el coste total.

#### Resultado calculado

Para:

```text
origen = A
destino = I
```

las distancias finales son:

| Vértice | Distancia | Predecesor |
|---|---:|---|
| A | 0 | — |
| B | 2 | C |
| C | 4 | A |
| D | 5 | A |
| E | 6 | B |
| F | 5 | E |
| G | 7 | F |
| H | 6 | G |
| I | 8 | H |

El camino mínimo es:

```text
A → C → B → E → F → G → H → I
```

Su coste es:

```text
4 - 2 + 4 - 1 + 2 - 1 + 2 = 8
```

Debido al orden de relajación elegido, el ejemplo completa ocho pasadas. La última no produce cambios y activa la terminación anticipada.

> **Idea clave:**  
> Bellman-Ford no convierte vértices en definitivos uno por uno. Recorre repetidamente todas las aristas hasta que las mejoras dejan de propagarse.

---

### 3.5.28. Resultado visual de Bellman-Ford

La imagen final generada por el script se encuentra en:

- [Ver `05_1_bellman_ford.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/05_1_bellman_ford.png)

![Estado final de Bellman-Ford](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/05_1_bellman_ford.png)

La imagen muestra un grafo dirigido, por lo que cada arista incluye una flecha.

Los pesos negativos se distinguen del resto y permiten comprobar que Bellman-Ford puede trabajar con ellos siempre que no exista un ciclo negativo alcanzable.

A la izquierda aparecen las tarjetas con:

```text
vértice
distancia
predecesor
```

En el estado final, las distancias alcanzables aparecen como resultados finales.

Las aristas verdes forman el árbol de predecesores y el camino seleccionado entre `A` e `I` aparece resaltado en rojo:

```text
A → C → B → E → F → G → H → I
```

Debajo del grafo aparece el orden completo de aristas utilizado durante cada pasada.

En el estado final, el panel informa de que Bellman-Ford ha terminado sin detectar un ciclo negativo alcanzable.

> **Interpretación:**  
> La visualización permite observar que los pesos negativos reducen algunas distancias, pero no provocan un descenso indefinido porque el grafo predeterminado no contiene ciclos negativos.

---

### 3.5.29. Vídeo o demostración visual de Bellman-Ford

[05_1_bellman_ford.webm](https://github.com/user-attachments/assets/65eb2d37-cacb-4ad0-a683-37dd99908461)

El vídeo muestra la ejecución completa del algoritmo, desde la inicialización hasta la comprobación final de ciclos negativos.

Durante la animación se observa:

1. la asignación de distancia `0` a `A`;
2. la asignación de infinito al resto de vértices;
3. el comienzo de cada pasada;
4. el recorrido ordenado de todas las aristas;
5. las aristas cuyo origen todavía no es alcanzable;
6. el cálculo de cada distancia candidata;
7. la actualización de distancias;
8. el cambio de predecesores;
9. las aristas que no producen mejoras;
10. la propagación gradual de los costes;
11. el final de cada pasada;
12. la pasada sin cambios;
13. la terminación anticipada;
14. la pasada adicional de comprobación;
15. la confirmación de que no existe un ciclo negativo;
16. el resaltado del camino mínimo.

El panel inferior permite seguir el orden de procesamiento:

```text
Amarillo → arista pendiente
Azul     → arista ya examinada
Rojo     → arista actual
Morado   → comprobación de ciclos negativos
```

Las tarjetas de la izquierda evolucionan desde:

```text
d = ∞
pred = —
```

hasta sus valores finales.

La animación muestra una diferencia importante respecto a Dijkstra y A*:

```text
Dijkstra y A* seleccionan candidatos mediante una cola de prioridad.
Bellman-Ford vuelve a recorrer todas las aristas durante varias pasadas.
```

Al terminar:

- todas las distancias alcanzables han convergido;
- los predecesores forman un árbol de caminos mínimos;
- no se detecta un ciclo negativo;
- el camino `A → I` tiene coste `8`.

> **Idea visual principal:**  
> Cada pasada permite que las mejoras avancen un poco más por el grafo hasta que una vuelta completa deja de modificar las distancias.

---

### 3.5.30. Código de Floyd-Warshall

El código completo del ejemplo se encuentra en:

- [Ver `05_2_floyd_warshall.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/05_2_floyd_warshall.py)

El script está guardado en:

```text
Grafos/03_algoritmos/05_2_floyd_warshall.py
```

Este archivo se encarga de:

1. crear el mismo grafo dirigido utilizado con Bellman-Ford;
2. construir la matriz inicial de distancias;
3. construir la matriz de siguientes;
4. habilitar progresivamente cada vértice como intermedio;
5. actualizar todas las distancias entre todos los pares;
6. registrar las mejoras;
7. reconstruir caminos mediante la matriz de siguientes;
8. detectar ciclos negativos mediante la diagonal;
9. comparar la matriz completa con NetworkX.

En este apartado solo se muestra el script que crea el grafo y ejecuta Floyd-Warshall. No se hace referencia al código encargado de representar la animación.

#### Definición de las aristas

Floyd-Warshall utiliza el mismo grafo dirigido que Bellman-Ford:

```python
def obtener_aristas_floyd_warshall():
    """
    Devuelve el mismo grafo dirigido utilizado con Bellman-Ford.

    Mantener los mismos pesos, incluidos los negativos, permite comparar:
    - Bellman-Ford: un origen hacia todos los destinos;
    - Floyd-Warshall: todos los orígenes hacia todos los destinos.
    """

    return [
        ("G", "I", 4),
        ("H", "I", 2),
        ("G", "H", -1),

        ("F", "H", 4),
        ("F", "G", 2),

        ("E", "G", 5),
        ("E", "F", -1),

        ("D", "F", 3),

        ("C", "E", 5),

        ("B", "F", 7),
        ("B", "E", 4),

        ("C", "B", -2),

        ("A", "D", 5),
        ("A", "C", 4),
        ("A", "B", 6),
    ]
```

Esto permite comparar directamente:

```text
Bellman-Ford  → un origen hacia todos los destinos
Floyd-Warshall → todos los orígenes hacia todos los destinos
```

#### Creación del grafo

La función `crear_grafo_floyd_warshall()` construye el grafo y contiene el mismo modo opcional para introducir un ciclo negativo:

```python
def crear_grafo_floyd_warshall(
    incluir_ciclo_negativo=False,
):
    """
    Crea el grafo dirigido ponderado del apartado.

    Por defecto contiene pesos negativos, pero no ciclos negativos.

    El modo opcional añade I→C con peso -5. Esa arista permite comprobar
    cómo Floyd-Warshall detecta un ciclo negativo mediante una entrada
    negativa en la diagonal de la matriz.
    """

    grafo = nx.DiGraph()

    aristas = obtener_aristas_floyd_warshall()

    if incluir_ciclo_negativo:
        aristas = list(aristas) + [
            ("I", "C", -5),
        ]

    grafo.add_weighted_edges_from(aristas)

    return grafo
```

En el modo normal:

```python
incluir_ciclo_negativo = False
```

El grafo contiene pesos negativos, pero ninguna entrada de la diagonal termina siendo negativa.

#### Construcción de las matrices iniciales

La función `crear_matrices_iniciales()` crea:

```text
distances[i][j]
next_nodes[i][j]
```

```python
def crear_matrices_iniciales(grafo):
    """
    Construye las matrices iniciales de distancia y siguiente vértice.

    Reglas:
    - d(i, i) = 0;
    - d(i, j) = peso de la arista directa;
    - d(i, j) = infinito si no hay conexión directa;
    - siguiente(i, j) = j cuando existe una arista directa.
    """

    nodes = sorted(grafo.nodes())

    distances = {
        origin: {
            destination: float("inf")
            for destination in nodes
        }
        for origin in nodes
    }

    next_nodes = {
        origin: {
            destination: None
            for destination in nodes
        }
        for origin in nodes
    }

    for node in nodes:
        distances[node][node] = 0
        next_nodes[node][node] = node

    for origin, destination, data in grafo.edges(data=True):
        weight = data.get("weight", 1)

        if weight < distances[origin][destination]:
            distances[origin][destination] = weight
            next_nodes[origin][destination] = destination

    return nodes, distances, next_nodes
```

Las reglas iniciales son:

```text
d(i, i) = 0
d(i, j) = peso(i, j) si existe una arista directa
d(i, j) = ∞ si no existe conexión directa
```

La matriz `next_nodes` guarda el siguiente vértice que debe visitarse para reconstruir el camino.

#### Copia de matrices

Cada estado necesita conservar una copia independiente:

```python
def copiar_matriz(matrix):
    """
    Crea una copia independiente de una matriz basada en diccionarios.
    """

    return {
        row_name: dict(row)
        for row_name, row in matrix.items()
    }
```

Sin esta copia, las matrices almacenadas en estados anteriores cambiarían al continuar el algoritmo.

#### Reconstrucción mediante la matriz de siguientes

La función `reconstruir_camino_floyd()` utiliza:

```text
next_nodes[actual][destino]
```

para avanzar por el camino:

```python
def reconstruir_camino_floyd(
    next_nodes,
    origin,
    destination,
):
    """
    Reconstruye un camino usando la matriz de siguientes.

    Se incluye una protección contra bucles para evitar una reconstrucción
    infinita si se intenta usar la matriz después de detectar un ciclo
    negativo.
    """

    if next_nodes[origin][destination] is None:
        return []

    path = [origin]
    current = origin
    maximum_steps = len(next_nodes) + 1

    for _ in range(maximum_steps):
        if current == destination:
            return path

        current = next_nodes[current][destination]

        if current is None:
            return []

        path.append(current)

    return []
```

A diferencia de Bellman-Ford, no se retrocede mediante predecesores. Se avanza desde el origen siguiendo la siguiente decisión almacenada.

#### Unión de caminos parciales

Durante una comparación mediante `k` se reconstruyen:

```text
i → k
k → j
```

La función `unir_caminos()` los combina sin repetir el intermedio:

```python
def unir_caminos(
    first_path,
    second_path,
):
    """
    Une i→k y k→j evitando repetir el vértice intermedio.
    """

    if not first_path or not second_path:
        return []

    return first_path + second_path[1:]
```

#### Registro de estados

La función `crear_estado_floyd_warshall()` guarda las matrices y la comparación actual:

```python
def crear_estado_floyd_warshall(
    nodes,
    distances,
    next_nodes,
    message,
    phase,
    processed_intermediates,
    current_k_index,
    total_k,
    total_updates,
    updates_for_k,
    active_i=None,
    active_j=None,
    active_k=None,
    action=None,
    candidate=None,
    old_distance=None,
    distance_ik=None,
    distance_kj=None,
    candidate_path=None,
    final_path=None,
    negative_cycle_nodes=None,
):
    """
    Crea una copia independiente de un estado de Floyd-Warshall.
    """

    return {
        "nodes": list(nodes),
        "distances": copiar_matriz(distances),
        "next_nodes": copiar_matriz(next_nodes),
        "active_i": active_i,
        "active_j": active_j,
        "active_k": active_k,
        "action": action,
        "candidate": candidate,
        "old_distance": old_distance,
        "distance_ik": distance_ik,
        "distance_kj": distance_kj,
        "candidate_path": list(candidate_path or []),
        "final_path": list(final_path or []),
        "phase": phase,
        "processed_intermediates": set(processed_intermediates),
        "current_k_index": current_k_index,
        "total_k": total_k,
        "total_updates": total_updates,
        "updates_for_k": updates_for_k,
        "negative_cycle_nodes": set(negative_cycle_nodes or set()),
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `nodes` | Orden de los vértices |
| `distances` | Matriz de distancias |
| `next_nodes` | Matriz de siguientes |
| `active_i` | Origen de la celda examinada |
| `active_j` | Destino de la celda examinada |
| `active_k` | Vértice intermedio |
| `candidate` | Coste de la ruta mediante `k` |
| `old_distance` | Coste anterior |
| `distance_ik` | Distancia de `i` a `k` |
| `distance_kj` | Distancia de `k` a `j` |
| `candidate_path` | Camino candidato |
| `processed_intermediates` | Intermedios ya completados |
| `total_updates` | Mejoras acumuladas |
| `updates_for_k` | Mejoras producidas por el intermedio actual |
| `negative_cycle_nodes` | Vértices con diagonal negativa |
| `final_path` | Camino seleccionado para la comparación |

#### Ejecución de Floyd-Warshall paso a paso

La función principal es `ejecutar_floyd_warshall_por_pasos()`:

```python
def ejecutar_floyd_warshall_por_pasos(
    grafo,
    origen_comparado,
    destino_comparado,
    registrar_comparaciones_sin_mejora=False,
):
    """
    Ejecuta Floyd-Warshall y registra sus estados principales.

    La actualización central es:

        d[i][j] = min(
            d[i][j],
            d[i][k] + d[k][j]
        )

    Para mantener una animación de duración razonable, por defecto se
    registran:
    - inicio y final de cada intermedio k;
    - todas las mejoras;
    - comprobación final de la diagonal.

    Si ``registrar_comparaciones_sin_mejora`` es verdadero, también se
    guarda cada comparación válida que no produce una mejora.
    """

    if origen_comparado not in grafo:
        raise ValueError(
            f"El origen {origen_comparado!r} no existe en el grafo."
        )

    if destino_comparado not in grafo:
        raise ValueError(
            f"El destino {destino_comparado!r} no existe en el grafo."
        )

    nodes, distances, next_nodes = crear_matrices_iniciales(grafo)

    states = []
    processed_intermediates = set()
    total_updates = 0

    states.append(
        crear_estado_floyd_warshall(
            nodes=nodes,
            distances=distances,
            next_nodes=next_nodes,
            message=(
                "Matriz inicial: cero en la diagonal, pesos directos "
                "en las aristas e infinito cuando no existe conexión."
            ),
            phase="initial",
            processed_intermediates=processed_intermediates,
            current_k_index=0,
            total_k=len(nodes),
            total_updates=0,
            updates_for_k=0,
        )
    )

    for k_index, k_node in enumerate(nodes, start=1):
        updates_for_k = 0

        states.append(
            crear_estado_floyd_warshall(
                nodes=nodes,
                distances=distances,
                next_nodes=next_nodes,
                message=(
                    f"Se habilita {k_node} como posible vértice "
                    "intermedio de todos los caminos."
                ),
                phase="intermediate_start",
                processed_intermediates=processed_intermediates,
                current_k_index=k_index,
                total_k=len(nodes),
                total_updates=total_updates,
                updates_for_k=updates_for_k,
                active_k=k_node,
            )
        )

        for i_node in nodes:
            if distances[i_node][k_node] == float("inf"):
                continue

            for j_node in nodes:
                if distances[k_node][j_node] == float("inf"):
                    continue

                old_distance = distances[i_node][j_node]
                distance_ik = distances[i_node][k_node]
                distance_kj = distances[k_node][j_node]
                candidate = distance_ik + distance_kj

                path_i_k = reconstruir_camino_floyd(
                    next_nodes=next_nodes,
                    origin=i_node,
                    destination=k_node,
                )

                path_k_j = reconstruir_camino_floyd(
                    next_nodes=next_nodes,
                    origin=k_node,
                    destination=j_node,
                )

                candidate_path = unir_caminos(
                    first_path=path_i_k,
                    second_path=path_k_j,
                )

                if candidate < old_distance:
                    distances[i_node][j_node] = candidate
                    next_nodes[i_node][j_node] = (
                        next_nodes[i_node][k_node]
                    )

                    updates_for_k += 1
                    total_updates += 1

                    states.append(
                        crear_estado_floyd_warshall(
                            nodes=nodes,
                            distances=distances,
                            next_nodes=next_nodes,
                            message=(
                                f"Mejora para {i_node}→{j_node}: "
                                f"pasar por {k_node} reduce el coste de "
                                f"{old_distance} a {candidate}."
                            ),
                            phase="iteration",
                            processed_intermediates=processed_intermediates,
                            current_k_index=k_index,
                            total_k=len(nodes),
                            total_updates=total_updates,
                            updates_for_k=updates_for_k,
                            active_i=i_node,
                            active_j=j_node,
                            active_k=k_node,
                            action="improvement",
                            candidate=candidate,
                            old_distance=old_distance,
                            distance_ik=distance_ik,
                            distance_kj=distance_kj,
                            candidate_path=candidate_path,
                        )
                    )

                elif registrar_comparaciones_sin_mejora:
                    states.append(
                        crear_estado_floyd_warshall(
                            nodes=nodes,
                            distances=distances,
                            next_nodes=next_nodes,
                            message=(
                                f"Pasar de {i_node} a {j_node} mediante "
                                f"{k_node} costaría {candidate}; no mejora "
                                f"el valor actual ({old_distance})."
                            ),
                            phase="iteration",
                            processed_intermediates=processed_intermediates,
                            current_k_index=k_index,
                            total_k=len(nodes),
                            total_updates=total_updates,
                            updates_for_k=updates_for_k,
                            active_i=i_node,
                            active_j=j_node,
                            active_k=k_node,
                            action="no_improvement",
                            candidate=candidate,
                            old_distance=old_distance,
                            distance_ik=distance_ik,
                            distance_kj=distance_kj,
                            candidate_path=candidate_path,
                        )
                    )

        processed_intermediates.add(k_node)

        states.append(
            crear_estado_floyd_warshall(
                nodes=nodes,
                distances=distances,
                next_nodes=next_nodes,
                message=(
                    f"Finaliza el intermedio {k_node} con "
                    f"{updates_for_k} mejora(s)."
                ),
                phase="intermediate_end",
                processed_intermediates=processed_intermediates,
                current_k_index=k_index,
                total_k=len(nodes),
                total_updates=total_updates,
                updates_for_k=updates_for_k,
                active_k=k_node,
            )
        )

    negative_cycle_nodes = {
        node
        for node in nodes
        if distances[node][node] < 0
    }

    if negative_cycle_nodes:
        final_path = []
        path_cost = None
        final_message = (
            "Floyd-Warshall ha detectado una entrada negativa en la "
            "diagonal. Existe al menos un ciclo negativo."
        )
    else:
        final_path = reconstruir_camino_floyd(
            next_nodes=next_nodes,
            origin=origen_comparado,
            destination=destino_comparado,
        )
        path_cost = distances[origen_comparado][destino_comparado]
        final_message = (
            "Floyd-Warshall ha terminado. La matriz contiene las "
            "distancias mínimas entre todos los pares y se resalta "
            f"el camino {origen_comparado}→{destino_comparado}."
        )

    states.append(
        crear_estado_floyd_warshall(
            nodes=nodes,
            distances=distances,
            next_nodes=next_nodes,
            message=final_message,
            phase="finished",
            processed_intermediates=processed_intermediates,
            current_k_index=len(nodes),
            total_k=len(nodes),
            total_updates=total_updates,
            updates_for_k=0,
            final_path=final_path,
            negative_cycle_nodes=negative_cycle_nodes,
        )
    )

    return {
        "states": states,
        "nodes": nodes,
        "distances": distances,
        "next_nodes": next_nodes,
        "negative_cycle_nodes": negative_cycle_nodes,
        "total_updates": total_updates,
        "path": final_path,
        "path_cost": path_cost,
    }
```

La actualización central es:

```text
d[i][j] = min(
    d[i][j],
    d[i][k] + d[k][j]
)
```

Los tres niveles conceptuales son:

```text
k → vértice intermedio permitido
i → origen
j → destino
```

La alternativa se calcula mediante:

```python
candidate = distance_ik + distance_kj
```

Si:

```python
candidate < old_distance
```

se actualizan:

```python
distances[i_node][j_node] = candidate
next_nodes[i_node][j_node] = next_nodes[i_node][k_node]
```

El programa registra por defecto:

- el comienzo de cada intermedio;
- todas las mejoras;
- el final de cada intermedio;
- el resultado final.

También puede activarse:

```python
registrar_comparaciones_sin_mejora = True
```

para guardar todas las comparaciones válidas. Esto hace que el vídeo sea considerablemente más largo.

Al finalizar, los ciclos negativos se detectan mediante:

```python
distances[node][node] < 0
```

#### Comprobación con NetworkX

La implementación se compara con:

```text
nx.floyd_warshall_predecessor_and_distance
nx.negative_edge_cycle
nx.reconstruct_path
```

```python
def comprobar_con_networkx(
    grafo,
    origen,
    destino,
    resultado,
):
    """
    Compara matrices, camino y detección de ciclos con NetworkX.
    """

    predecessors_nx, distances_nx = (
        nx.floyd_warshall_predecessor_and_distance(
            grafo,
            weight="weight",
        )
    )

    negative_cycle_nx = nx.negative_edge_cycle(
        grafo,
        weight="weight",
    )

    distances_match = all(
        resultado["distances"][origin][destination]
        == distances_nx[origin][destination]
        for origin in resultado["nodes"]
        for destination in resultado["nodes"]
    )

    if negative_cycle_nx:
        path_nx = []
        cost_nx = None
    else:
        path_nx = nx.reconstruct_path(
            origen,
            destino,
            predecessors_nx,
        )
        cost_nx = distances_nx[origen][destino]

    return {
        "negative_cycle_match": (
            bool(resultado["negative_cycle_nodes"])
            == negative_cycle_nx
        ),
        "distances_match": distances_match,
        "path_match": resultado["path"] == path_nx,
        "cost_match": resultado["path_cost"] == cost_nx,
        "networkx_path": path_nx,
        "networkx_cost": cost_nx,
    }
```

Se comprueba:

- toda la matriz de distancias;
- la detección de ciclos negativos;
- el camino seleccionado;
- el coste del camino.

#### Matriz final de distancias

El símbolo `∞` indica que el destino no es alcanzable desde el origen de la fila.

| Desde / hasta | A | B | C | D | E | F | G | H | I |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 0 | 2 | 4 | 5 | 6 | 5 | 7 | 6 | 8 |
| B | ∞ | 0 | ∞ | ∞ | 4 | 3 | 5 | 4 | 6 |
| C | ∞ | -2 | 0 | ∞ | 2 | 1 | 3 | 2 | 4 |
| D | ∞ | ∞ | ∞ | 0 | ∞ | 3 | 5 | 4 | 6 |
| E | ∞ | ∞ | ∞ | ∞ | 0 | -1 | 1 | 0 | 2 |
| F | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | 2 | 1 | 3 |
| G | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | -1 | 1 |
| H | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 | 2 |
| I | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | ∞ | 0 |

Para comparar con Bellman-Ford se selecciona:

```text
A → I
```

El camino mínimo es:

```text
A → C → B → E → F → G → H → I
```

con coste:

```text
8
```

El ejemplo registra `43` mejoras de la matriz.

> **Idea clave:**  
> Floyd-Warshall no parte de un único origen. Calcula simultáneamente las mejores distancias entre todos los pares al permitir progresivamente nuevos vértices intermedios.

---

### 3.5.31. Resultado visual de Floyd-Warshall

La imagen final generada por el script se encuentra en:

- [Ver `05_2_floyd_warshall.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/05_2_floyd_warshall.png)

![Estado final de Floyd-Warshall](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/05_2_floyd_warshall.png)

La parte superior muestra el mismo grafo dirigido y ponderado utilizado con Bellman-Ford.

El camino mínimo elegido para comparar ambos algoritmos aparece resaltado:

```text
A → C → B → E → F → G → H → I
```

A la izquierda aparece la fila de la matriz correspondiente al origen seleccionado. Cada tarjeta contiene:

```text
destino
distancia
siguiente vértice
```

Debajo del grafo se muestra la matriz completa de distancias entre todos los pares.

En el estado final:

- todos los vértices han sido utilizados como posibles intermedios;
- la matriz contiene los costes mínimos;
- la diagonal permanece igual a cero;
- no se detecta ningún ciclo negativo;
- el camino `A → I` tiene coste `8`.

> **Interpretación:**  
> Bellman-Ford muestra una lista de distancias desde `A`. Floyd-Warshall contiene esa misma información en la fila `A`, pero además calcula las filas correspondientes a todos los demás orígenes.

---

### 3.5.32. Vídeo o demostración visual de Floyd-Warshall

[05_2_floyd_warshall.webm](https://github.com/user-attachments/assets/539b0c14-a6cd-4a61-8e79-91dd44a7b227)

El vídeo muestra la evolución completa de la matriz desde las conexiones directas hasta las distancias mínimas entre todos los pares.

Durante la animación se observa:

1. la construcción de la matriz inicial;
2. los ceros de la diagonal;
3. los pesos de las aristas directas;
4. los valores infinitos;
5. la selección del vértice intermedio `k`;
6. la selección del origen `i`;
7. la selección del destino `j`;
8. la comparación de la ruta actual con la ruta mediante `k`;
9. el resaltado de `d[i][k]`;
10. el resaltado de `d[k][j]`;
11. el cálculo de la distancia candidata;
12. la actualización de `d[i][j]`;
13. el cambio de la matriz de siguientes;
14. el número de mejoras de cada intermedio;
15. el avance por todos los vértices intermedios;
16. la comprobación de la diagonal;
17. la reconstrucción del camino `A → I`;
18. el resaltado del camino mínimo final.

La operación visible durante cada mejora es:

```text
d[i][j] = min(
    d[i][j],
    d[i][k] + d[k][j]
)
```

Los colores permiten reconocer:

```text
Morado   → vértice intermedio k
Rojo     → origen i
Naranja  → destino j
Amarillo → valores d[i][k] y d[k][j]
Verde    → celda mejorada
Azul     → intermedio ya procesado
```

La fila de tarjetas de la izquierda permite comparar Floyd-Warshall con los algoritmos anteriores:

```text
Dijkstra y Bellman-Ford → distancia y predecesor
Floyd-Warshall          → distancia y siguiente vértice
```

Al finalizar:

- la matriz contiene las distancias mínimas entre todos los pares;
- la diagonal no contiene valores negativos;
- se han registrado `43` mejoras;
- el camino seleccionado coincide con Bellman-Ford;
- el coste final es `8`.

> **Idea visual principal:**  
> Floyd-Warshall construye las soluciones globales combinando caminos parciales. Cada nuevo intermedio puede mejorar simultáneamente numerosas parejas de origen y destino.

---

### 3.5.33. Errores comunes

| Error | Consecuencia |
|---|---|
| Aplicar Dijkstra con pesos negativos | Puede obtenerse una distancia incorrecta |
| Confundir arista negativa con ciclo negativo | Una arista negativa aislada no invalida Bellman-Ford |
| Omitir la pasada adicional de Bellman-Ford | No se detectan ciclos negativos |
| Relajar desde un vértice con distancia infinita | Pueden aparecer operaciones sin sentido |
| Realizar menos de `V - 1` pasadas sin comprobar cambios | Algunas mejoras pueden no propagarse |
| No actualizar predecesores | No pueden reconstruirse caminos |
| Interpretar una distancia afectada por ciclo negativo como finita | El resultado carece de mínimo |
| Inicializar mal la diagonal de Floyd-Warshall | Se alteran los caminos vacíos |
| Usar cero para representar ausencia de arista | Se confunde con una arista de coste cero |
| Cambiar el orden de los bucles de Floyd-Warshall | Puede romperse la interpretación dinámica |
| Actualizar una matriz sin conservar el significado de `k` | Se dificulta demostrar la corrección |
| No comprobar la diagonal final | No se detectan ciclos negativos |
| Usar Floyd-Warshall para un grafo enorme y disperso | Se desperdician tiempo y memoria |
| Ejecutar Floyd-Warshall para una única consulta | Puede ser innecesariamente costoso |
| Confundir todos los pares con un único origen | Se elige un algoritmo inadecuado |

---

### 3.5.34. Relación con optimización y planificación global

Los algoritmos de caminos mínimos pueden interpretarse como métodos de optimización discreta.

Buscan minimizar:

```text
suma de costes de las transiciones
```

sujeta a la restricción de que las aristas formen un camino válido.

Bellman-Ford utiliza relajaciones repetidas para propagar cotas superiores.

Floyd-Warshall utiliza programación dinámica para combinar soluciones de subproblemas.

En planificación global:

```text
Estado inicial
    ↓
Grafo de estados o mapa
    ↓
Algoritmo de caminos mínimos
    ↓
Secuencia de estados de menor coste
```

La calidad del resultado depende de cómo se definan los pesos.

---

### 3.5.35. Relación con Graph SLAM

Bellman-Ford y Floyd-Warshall no optimizan directamente un grafo de poses.

Graph SLAM resuelve un problema continuo de estimación:

```text
ajustar poses para reducir errores de medición
```

Los algoritmos de caminos mínimos resuelven un problema discreto:

```text
elegir una secuencia de vértices con coste mínimo
```

Ambos pueden formar parte del mismo sistema:

```text
Graph SLAM construye o corrige el mapa
    ↓
El mapa se transforma en un grafo de navegación
    ↓
Bellman-Ford, Floyd-Warshall, Dijkstra o A*
calculan rutas o tablas de costes
```

---

### 3.5.36. Resumen del apartado

Ideas principales:

- Dijkstra y A* no deben aplicarse directamente con pesos negativos.
- Bellman-Ford calcula caminos mínimos desde un origen.
- Bellman-Ford admite pesos negativos.
- Bellman-Ford relaja todas las aristas repetidamente.
- Se necesitan como máximo `|V| - 1` pasadas.
- Una pasada sin cambios permite terminar anticipadamente.
- Una pasada adicional detecta ciclos negativos alcanzables.
- Un ciclo negativo permite reducir el coste indefinidamente.
- Bellman-Ford tiene complejidad `O(VE)`.
- Floyd-Warshall calcula caminos mínimos entre todos los pares.
- Floyd-Warshall utiliza una matriz de distancias.
- Su actualización central compara una ruta directa con una ruta mediante `k`.
- Floyd-Warshall utiliza programación dinámica.
- Puede reconstruir caminos mediante una matriz de siguientes.
- Una diagonal negativa revela ciclos negativos.
- Floyd-Warshall tiene complejidad `O(V³)`.
- Bellman-Ford es apropiado para un origen con pesos negativos.
- Floyd-Warshall es apropiado para muchas consultas en grafos pequeños o medianos.
- En robótica pueden utilizarse para planificación global, tablas de costes y diagnóstico de modelos.

---

### 3.5.37. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, pesos y predecesores |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Trabaja con grafos dirigidos y ponderados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce caminos y ciclos necesarios para entender ciclos negativos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Bellman-Ford utiliza listas de aristas y Floyd-Warshall matrices |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Permite comparar pesos no negativos con pesos negativos |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* utiliza heurística; Bellman-Ford y Floyd-Warshall no |
| [4.2. Grafos para navegación](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Las distancias pueden utilizarse en planificación global |
| [4.3. Grafos para planificación de movimiento](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Los estados y transiciones pueden modelarse con costes |
| [6.1. Introducción a SLAM](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam) | El mapa estimado puede convertirse en un grafo de navegación |
| [6.2. Pose Graph SLAM](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Contrasta optimización de poses con caminos mínimos |

---

### 3.5.38. Siguiente lectura recomendada

Después de estudiar Bellman-Ford y Floyd-Warshall, las siguientes lecturas recomendadas son:

1. [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#36-árboles-de-expansión-mínima-prim-y-kruskal)  
   Para estudiar cómo conectar todos los vértices con coste total mínimo.

2. [3.7. Union-Find y componentes conectadas](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas)  
   Para gestionar conjuntos disjuntos y detectar conexiones.

3. [4.2. Grafos para navegación](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para aplicar caminos mínimos a mapas de robots.

4. [4.3. Grafos para planificación de movimiento](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para conectar los algoritmos con espacios de estados y trayectorias.

> **Idea de continuidad:**  
> Los caminos mínimos optimizan una ruta entre vértices. Los árboles de expansión mínima estudiarán un problema diferente: conectar todos los vértices reduciendo el coste total de la estructura.

---

<a id="continuacion-en-grafos-2"></a>

## ➡️ Continuación de la hoja

### [Grafos (2) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **3.6–3.10. Algoritmos fundamentales en grafos.**
- **4.1–4.2. Grafos aplicados a robótica.**

### [Grafos (3) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **4.3–4.5. Grafos aplicados a robótica.**
- **5.1–5.4. Matemáticas para optimización en grafos.**

### [Grafos (4) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **5.5–5.7. Matemáticas para optimización en grafos.**
- **6.1–6.2. Introducción a SLAM y Pose Graph SLAM.**

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **6.3–6.6. Loop closure, landmarks, error pose-landmark y asociación de datos.**

### [Grafos (6) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- **6.7–6.8. Funciones robustas y SLAM multi-robot.**
- **7. Herramientas, ejercicios y proyecto final.**
- **8. Resumen, códigos y conexiones.**

> **Siguiente lectura recomendada:**  
> [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-6-arboles-de-expansion-minima-prim-y-kruskal)

---

---

<a id="3-6-arboles-de-expansion-minima-prim-y-kruskal"></a>

## 3.6. Árboles de expansión mínima: Prim y Kruskal

Un **árbol de expansión mínima** permite conectar todos los vértices de un grafo ponderado utilizando un subconjunto de sus aristas cuyo coste total sea el menor posible.

La estructura obtenida debe cumplir simultáneamente tres condiciones:

1. contiene todos los vértices del grafo;
2. permanece conectada;
3. no contiene ciclos.

Si el grafo tiene `|V|` vértices, cualquier árbol de expansión contiene exactamente:

```text
|V| - 1
```

aristas.

Entre todos los árboles de expansión posibles, se busca aquel cuya suma de pesos sea mínima.

Los dos algoritmos clásicos estudiados en este apartado son:

- **Prim**, que hace crecer un único árbol desde un vértice inicial;
- **Kruskal**, que ordena las aristas y une progresivamente componentes diferentes.

> **Idea principal:**  
> No se busca el camino más barato entre dos vértices concretos. Se busca una estructura que conecte todos los vértices con el menor coste total y sin formar ciclos.

---

### 3.6.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    MST["3.6. Árboles de expansión mínima"]

    SEC3 --> MST

    MST --> BASE["Árbol de expansión"]
    MST --> PROP["Propiedades de corte y ciclo"]
    MST --> PRIM["Algoritmo de Prim"]
    MST --> KRUSKAL["Algoritmo de Kruskal"]
    MST --> UF["Union-Find"]
    MST --> COMP["Comparación"]
    MST --> APP["Aplicaciones"]
    MST --> CODE["Código, imagen y vídeo"]

    PRIM --> FRONT["Frontera del árbol"]
    KRUSKAL --> SORT["Ordenación de aristas"]
    UF --> CYCLE["Detección de ciclos"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,MST section;
    class BASE,PROP,PRIM,KRUSKAL,UF,COMP,APP,CODE,FRONT,SORT,CYCLE item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click MST "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#36-árboles-de-expansión-mínima-prim-y-kruskal" "Ir a 3.6. Árboles de expansión mínima"
    click BASE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#364-qué-es-un-árbol-de-expansión" "Ir a 3.6.4. Qué es un árbol de expansión"
    click PROP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3610-propiedad-del-corte" "Ir a 3.6.10. Propiedad del corte"
    click PRIM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3613-algoritmo-de-prim" "Ir a 3.6.13. Algoritmo de Prim"
    click KRUSKAL "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3619-algoritmo-de-kruskal" "Ir a 3.6.19. Algoritmo de Kruskal"
    click UF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3621-union-find-en-kruskal" "Ir a 3.6.21. Union-Find en Kruskal"
    click COMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3625-comparación-entre-prim-y-kruskal" "Ir a 3.6.25. Comparación"
    click APP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3626-aplicaciones-generales" "Ir a 3.6.26. Aplicaciones"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3629-código-del-apartado" "Ir a 3.6.29. Código del apartado"
```

---

### 3.6.2. Objetivo del apartado

El objetivo de este apartado es comprender qué es un árbol de expansión mínima y cómo lo construyen Prim y Kruskal.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué diferencia existe entre un árbol y un árbol de expansión?
- ¿Por qué un árbol de expansión tiene `|V| - 1` aristas?
- ¿Qué significa minimizar el coste total de conexión?
- ¿En qué se diferencia un árbol de expansión mínima de un camino mínimo?
- ¿Cuándo existe un árbol de expansión?
- ¿Puede haber varios árboles de expansión mínima?
- ¿Qué es una arista segura?
- ¿Qué expresa la propiedad del corte?
- ¿Qué expresa la propiedad del ciclo?
- ¿Cómo hace crecer Prim un único árbol?
- ¿Qué contiene la frontera de Prim?
- ¿Cómo procesa Kruskal las aristas?
- ¿Cómo detecta Kruskal que una arista formaría un ciclo?
- ¿Qué papel desempeña Union-Find?
- ¿Qué complejidad tienen ambos algoritmos?
- ¿Qué ocurre si el grafo no es conexo?
- ¿Se admiten pesos negativos?
- ¿Qué algoritmo conviene utilizar según la representación del grafo?
- ¿Cómo se aplican estos conceptos al diseño de redes y a la robótica?

---

### 3.6.3. Motivación: conectar todo con el menor coste

Supongamos que se quiere conectar un conjunto de instalaciones mediante cable.

Cada instalación es un vértice.

Cada conexión posible es una arista.

El peso representa el coste de instalar esa conexión.

Ejemplo:

```text
A ---4--- B
|         |
2         5
|         |
C ---3--- D
```

El objetivo no es encontrar una ruta entre `A` y `D`.

El objetivo es conectar:

```text
A, B, C y D
```

gastando lo mínimo posible.

No hace falta conservar todas las conexiones disponibles. Basta con seleccionar las necesarias para que cualquier instalación pueda alcanzar a las demás.

Además, una conexión redundante que forme un ciclo puede eliminarse sin perder conectividad.

Por eso la solución óptima tiene forma de árbol.

---

### 3.6.4. Qué es un árbol de expansión

Sea un grafo no dirigido y conexo:

```text
G = (V, E)
```

Un **árbol de expansión** de `G` es un subgrafo:

```text
T = (V, E_T)
```

que cumple:

```text
E_T ⊆ E
```

y además:

- contiene todos los vértices de `G`;
- es conexo;
- no contiene ciclos.

La palabra **expansión** indica que el árbol abarca o cubre todos los vértices del grafo original.

La palabra **árbol** indica que la estructura resultante es conexa y acíclica.

---

### 3.6.5. Número de aristas de un árbol de expansión

Todo árbol con `|V|` vértices tiene exactamente:

```text
|V| - 1
```

aristas.

Ejemplos:

| Vértices | Aristas de cualquier árbol |
|---:|---:|
| 1 | 0 |
| 2 | 1 |
| 3 | 2 |
| 5 | 4 |
| 10 | 9 |
| 100 | 99 |

Si una estructura conexa tiene menos de `|V| - 1` aristas, no puede conectar todos los vértices.

Si una estructura conexa tiene más de `|V| - 1` aristas, contiene al menos un ciclo.

Por tanto, en un árbol de expansión:

```text
número de aristas seleccionadas = número de vértices - 1
```

Esta igualdad es también una condición de parada útil para Prim y Kruskal.

---

### 3.6.6. Qué es un árbol de expansión mínima

En un grafo ponderado, cada arista tiene un peso:

```text
w(u, v)
```

El coste de un árbol de expansión es:

```text
coste(T) = Σ w(e)
           e ∈ T
```

Un **árbol de expansión mínima**, abreviado normalmente como **MST** por *Minimum Spanning Tree*, es un árbol de expansión cuyo coste total es menor o igual que el de cualquier otro árbol de expansión.

Formalmente:

```text
T* = arg min coste(T)
```

entre todos los árboles de expansión posibles.

El objetivo es minimizar la suma global de las aristas seleccionadas.

---

### 3.6.7. Condiciones del problema

El problema clásico de árbol de expansión mínima se define sobre un grafo:

- no dirigido;
- ponderado;
- conexo.

#### Grafo no dirigido

Una conexión:

```text
u — v
```

puede utilizarse en ambos sentidos.

#### Grafo ponderado

Cada arista tiene un coste, distancia, tiempo o medida equivalente.

#### Grafo conexo

Debe existir algún camino entre cualquier par de vértices.

Si el grafo no es conexo, no existe un único árbol que abarque todos sus vértices. En ese caso se obtiene un **bosque de expansión mínima**.

---

### 3.6.8. Diferencia entre camino mínimo y árbol de expansión mínima

Aunque ambos problemas utilizan grafos ponderados, sus objetivos son diferentes.

| Problema | Objetivo |
|---|---|
| Camino mínimo | Conectar un origen con un destino |
| Dijkstra desde un origen | Obtener distancias desde un origen |
| A* | Llegar a un objetivo guiado por una heurística |
| Árbol de expansión mínima | Conectar todos los vértices con coste total mínimo |

Un MST no garantiza que el camino entre dos vértices dentro del árbol sea el camino más corto que existía en el grafo original.

Ejemplo conceptual:

```text
A —1— B —1— C
 \         /
  \———2——/
```

Un árbol mínimo puede seleccionar:

```text
A — B — C
```

con coste total:

```text
2
```

Pero el camino entre `A` y `C` dentro del árbol cuesta:

```text
1 + 1 = 2
```

En otros ejemplos, el camino dentro del MST puede ser mayor que una arista directa descartada.

> **Conclusión:**  
> Un MST minimiza el coste total de la red, no necesariamente cada ruta individual.

---

### 3.6.9. ¿Puede haber varios árboles mínimos?

Sí.

Si existen empates entre pesos, varios árboles diferentes pueden tener el mismo coste mínimo.

Ejemplo:

```text
A —1— B
|     / |
1   1   1
| /     |
C —1— D
```

Con varios pesos iguales, pueden seleccionarse distintas combinaciones de tres aristas sin formar ciclos y obtener el mismo coste.

Si todos los pesos del grafo son diferentes, el árbol de expansión mínima es único.

La afirmación inversa no siempre es necesaria: un grafo puede tener pesos repetidos y aun así poseer un MST único.

---

### 3.6.10. Propiedad del corte

Un **corte** divide los vértices en dos conjuntos no vacíos:

```text
S
V - S
```

Una arista cruza el corte si conecta un vértice de `S` con uno de `V - S`.

La propiedad del corte afirma, de forma simplificada:

> La arista de menor peso que cruza un corte compatible con la solución parcial es segura para algún árbol de expansión mínima.

Ejemplo:

```text
S = {A, B, C}
V - S = {D, E, F}
```

Aristas que cruzan:

```text
C — D = 4
B — E = 7
A — F = 9
```

La arista:

```text
C — D = 4
```

es la más barata del corte y puede incorporarse de manera segura.

Prim aplica esta idea continuamente: el conjunto `S` contiene los vértices ya incluidos en el árbol.

Kruskal también puede interpretarse mediante cortes entre componentes diferentes.

---

### 3.6.11. Propiedad del ciclo

Supongamos que un ciclo contiene una arista cuyo peso es estrictamente mayor que el de todas las demás aristas del ciclo.

La propiedad del ciclo afirma:

> Esa arista más pesada no pertenece a ningún árbol de expansión mínima.

Ejemplo:

```text
A —2— B
|     / 
6   3
| /
C
```

El ciclo contiene pesos:

```text
2, 3, 6
```

La arista de peso `6` puede descartarse.

Al eliminarla, `A`, `B` y `C` siguen conectados mediante las otras dos aristas, y el coste total disminuye.

Kruskal evita formar ciclos precisamente porque una arista que cierra un ciclo es redundante para la conectividad.

---

### 3.6.12. Aristas seguras y solución parcial

Durante la ejecución no se conoce todavía el árbol completo.

Se mantiene un conjunto de aristas seleccionadas:

```text
A
```

Una arista es **segura** si puede añadirse sin impedir que la solución parcial se complete hasta formar algún MST.

Prim y Kruskal siguen estrategias voraces:

```text
seleccionar una arista localmente barata y segura
```

La elección voraz es correcta gracias a las propiedades del corte y del ciclo.

---

### 3.6.13. Algoritmo de Prim

Prim construye un único árbol que crece desde un vértice inicial.

Proceso conceptual:

1. elegir un vértice inicial;
2. marcarlo como incluido;
3. considerar las aristas que salen del árbol hacia vértices externos;
4. seleccionar la arista de menor peso;
5. incorporar el nuevo vértice y la arista;
6. repetir hasta incluir todos los vértices.

El conjunto de vértices incluidos permanece conectado durante toda la ejecución.

> **Idea de Prim:**  
> Hacer crecer una única región conectada añadiendo siempre la conexión más barata hacia el exterior.

---

### 3.6.14. Frontera de Prim

Sea:

```text
S = vértices ya incluidos
```

La frontera contiene las aristas:

```text
(u, v)
```

tales que:

```text
u ∈ S
v ∉ S
```

Solo estas aristas pueden añadir un vértice nuevo sin desconectar el árbol.

Ejemplo:

```text
S = {A, C}
```

Aristas de frontera:

```text
A — B
A — D
C — B
C — E
```

No se consideran como candidatas:

- aristas cuyos dos extremos están dentro de `S`;
- aristas cuyos dos extremos están fuera de `S`.

---

### 3.6.15. Cola de prioridad en Prim

Una implementación eficiente utiliza una cola de prioridad.

Cada entrada puede contener:

```text
(peso, origen, destino)
```

La cola devuelve la arista de frontera con menor peso.

Cuando una arista conecta dos vértices ya incluidos, su entrada queda obsoleta y se descarta.

Otra implementación mantiene para cada vértice externo:

```text
clave[v] = menor peso conocido para conectarlo al árbol
padre[v] = vértice que proporciona esa conexión
```

En este formato, la cola almacena:

```text
(clave[v], v)
```

Este segundo enfoque recuerda a Dijkstra, pero la interpretación de la clave es diferente.

---

### 3.6.16. Prim frente a Dijkstra

Prim y Dijkstra pueden parecer similares porque ambos:

- comienzan en un vértice;
- utilizan una cola de prioridad;
- añaden un vértice en cada iteración;
- mantienen padres o predecesores.

Sin embargo, su prioridad representa cantidades diferentes.

#### Dijkstra

```text
prioridad[v] =
distancia acumulada desde el origen hasta v
```

#### Prim

```text
prioridad[v] =
peso de la arista más barata que conecta v con el árbol
```

Ejemplo:

```text
origen → ... → u —peso— v
```

Dijkstra utiliza:

```text
distancia[u] + peso(u, v)
```

Prim utiliza únicamente:

```text
peso(u, v)
```

> Prim minimiza el coste total del árbol.  
> Dijkstra minimiza distancias acumuladas desde un origen.

---

### 3.6.17. Pseudocódigo de Prim

Versión basada en aristas de frontera:

```text
PRIM(grafo, inicio):

    incluidos = {inicio}
    arbol = []
    coste_total = 0

    insertar en la cola
    todas las aristas que salen de inicio

    mientras la cola no esté vacía
    y falten vértices por incluir:

        (peso, u, v) =
            extraer arista de menor peso

        si v ya está incluido:
            continuar

        añadir (u, v) al árbol
        añadir v a incluidos
        coste_total += peso

        para cada vecino x de v:

            si x no está incluido:
                insertar (peso(v, x), v, x)

    devolver arbol y coste_total
```

Si el grafo es conexo, el resultado contiene:

```text
|V| - 1
```

aristas.

---

### 3.6.18. Ejemplo paso a paso de Prim

Consideremos:

```text
A —6— B
| \    |
2  7   5
|   \  |
C —4— D —1— E
 \3
  B
```

Usaremos las aristas:

| Arista | Peso |
|---|---:|
| A—B | 6 |
| A—C | 2 |
| A—D | 7 |
| B—C | 3 |
| B—E | 5 |
| C—D | 4 |
| D—E | 1 |
| D—F | 9 |
| E—F | 11 |

Inicio:

```text
A
```

#### Paso 1

Frontera:

```text
A—C = 2
A—B = 6
A—D = 7
```

Se elige:

```text
A—C = 2
```

#### Paso 2

Vértices incluidos:

```text
A, C
```

Candidatas relevantes:

```text
C—B = 3
C—D = 4
A—B = 6
A—D = 7
```

Se elige:

```text
C—B = 3
```

#### Paso 3

Incluidos:

```text
A, B, C
```

Candidatas:

```text
C—D = 4
B—E = 5
A—D = 7
```

Se elige:

```text
C—D = 4
```

#### Paso 4

Incluidos:

```text
A, B, C, D
```

Candidatas:

```text
D—E = 1
B—E = 5
D—F = 9
```

Se elige:

```text
D—E = 1
```

#### Paso 5

Incluidos:

```text
A, B, C, D, E
```

Para conectar `F`:

```text
D—F = 9
E—F = 11
```

Se elige:

```text
D—F = 9
```

Árbol obtenido:

```text
A—C
C—B
C—D
D—E
D—F
```

Coste:

```text
2 + 3 + 4 + 1 + 9 = 19
```

---

### 3.6.19. Algoritmo de Kruskal

Kruskal no comienza en un vértice concreto.

Inicialmente, cada vértice es una componente independiente.

Proceso:

1. ordenar todas las aristas de menor a mayor peso;
2. examinar las aristas en ese orden;
3. añadir una arista si conecta dos componentes diferentes;
4. rechazarla si sus extremos ya están conectados;
5. detenerse cuando se hayan seleccionado `|V| - 1` aristas.

Al principio existe un bosque:

```text
{A} {B} {C} {D} ...
```

Las componentes se van fusionando hasta formar un único árbol.

> **Idea de Kruskal:**  
> Seleccionar globalmente las aristas más baratas que no formen ciclos.

---

### 3.6.20. Ordenación de aristas en Kruskal

La lista de aristas se ordena por peso:

```text
peso menor → peso mayor
```

Ejemplo:

```text
D—E = 1
A—C = 2
B—C = 3
C—D = 4
B—E = 5
A—B = 6
A—D = 7
D—F = 9
E—F = 11
```

Kruskal examina exactamente ese orden.

Las aristas con el mismo peso pueden procesarse en distintos órdenes. Esto puede producir árboles diferentes con el mismo coste mínimo.

---

### 3.6.21. Union-Find en Kruskal

Kruskal necesita responder repetidamente:

```text
¿u y v pertenecen ya a la misma componente?
```

Si la respuesta es sí, añadir `u—v` formaría un ciclo.

La estructura **Union-Find**, también llamada **Disjoint Set Union**, ofrece dos operaciones principales.

#### `find(x)`

Devuelve el representante de la componente que contiene a `x`.

#### `union(x, y)`

Fusiona las componentes de `x` e `y`.

Criterio:

```text
si find(u) != find(v):
    seleccionar arista
    union(u, v)
si no:
    rechazar arista
```

Union-Find se estudiará con más detalle en el siguiente apartado.

---

### 3.6.22. Compresión de caminos y unión por rango

Union-Find puede optimizarse mediante dos técnicas.

#### Compresión de caminos

Al ejecutar:

```text
find(x)
```

los nodos visitados apuntan directamente al representante.

Esto aplana la estructura.

#### Unión por rango o tamaño

La componente más pequeña se conecta debajo de la más grande.

Esto evita árboles internos demasiado profundos.

Con ambas optimizaciones, las operaciones tienen un coste amortizado casi constante:

```text
O(α(V))
```

donde `α` es la función inversa de Ackermann, que crece extremadamente despacio.

---

### 3.6.23. Pseudocódigo de Kruskal

```text
KRUSKAL(grafo):

    aristas_ordenadas =
        ordenar aristas por peso ascendente

    crear una componente para cada vértice

    arbol = []
    coste_total = 0

    para cada arista (u, v, peso)
    en aristas_ordenadas:

        si find(u) != find(v):

            añadir (u, v) al árbol
            coste_total += peso

            union(u, v)

        si tamaño(arbol) == |V| - 1:
            terminar

    devolver arbol y coste_total
```

La condición:

```text
find(u) != find(v)
```

garantiza que la arista seleccionada no cierre un ciclo.

---

### 3.6.24. Ejemplo paso a paso de Kruskal

Con las aristas anteriores:

```text
D—E = 1
A—C = 2
B—C = 3
C—D = 4
B—E = 5
A—B = 6
A—D = 7
D—F = 9
E—F = 11
```

#### Estado inicial

```text
{A} {B} {C} {D} {E} {F}
```

#### Arista `D—E = 1`

Componentes diferentes.

Se selecciona:

```text
{D, E}
```

#### Arista `A—C = 2`

Componentes diferentes.

Se selecciona:

```text
{A, C}
```

#### Arista `B—C = 3`

`B` y `C` están en componentes diferentes.

Se selecciona:

```text
{A, B, C}
```

#### Arista `C—D = 4`

Une:

```text
{A, B, C}
```

con:

```text
{D, E}
```

Se selecciona:

```text
{A, B, C, D, E}
```

#### Arista `B—E = 5`

Ambos extremos ya pertenecen a la misma componente.

Se rechaza porque formaría un ciclo.

#### Aristas `A—B = 6` y `A—D = 7`

También se rechazan por formar ciclos.

#### Arista `D—F = 9`

`F` sigue aislado.

Se selecciona.

Resultado:

```text
D—E
A—C
B—C
C—D
D—F
```

Coste total:

```text
1 + 2 + 3 + 4 + 9 = 19
```

El resultado coincide con Prim.

---

### 3.6.25. Comparación entre Prim y Kruskal

| Característica | Prim | Kruskal |
|---|---|---|
| Estrategia | Hace crecer un árbol | Fusiona componentes |
| Inicio | Necesita vértice inicial | No necesita inicio |
| Elección | Menor arista de la frontera | Menor arista global segura |
| Estructura principal | Cola de prioridad | Ordenación + Union-Find |
| Estado intermedio | Un árbol conectado | Un bosque |
| Detección de ciclos | Evita destinos ya incluidos | Compara componentes |
| Grafos densos | Puede ser muy conveniente | Debe ordenar muchas aristas |
| Grafos dispersos | También eficiente con heap | Suele ser muy natural |
| Resultado | MST | MST |
| Coste final | El mismo mínimo | El mismo mínimo |

#### Cuándo puede ser más natural Prim

- grafo representado mediante listas de adyacencia;
- se desea crecer desde una región concreta;
- grafo relativamente denso;
- ya existe una cola de prioridad disponible.

#### Cuándo puede ser más natural Kruskal

- se dispone de una lista de aristas;
- el grafo es disperso;
- las aristas pueden ordenarse fácilmente;
- se quiere mostrar explícitamente la evolución de las componentes;
- ya se dispone de Union-Find.

---

### 3.6.26. Aplicaciones generales

Los árboles de expansión mínima aparecen en problemas de diseño de redes.

#### Redes de comunicación

Conectar edificios, routers o estaciones reduciendo la longitud total de cable.

#### Redes eléctricas

Seleccionar conexiones que unan todos los puntos con un coste global pequeño.

#### Carreteras y caminos

Diseñar una red básica de conexión entre poblaciones.

#### Tuberías

Unir depósitos, plantas y puntos de distribución.

#### Redes de sensores

Conectar sensores reduciendo consumo o longitud total de enlace.

#### Clustering

Kruskal está relacionado con el clustering jerárquico de enlace simple.

Si se construye un MST y se eliminan las aristas más pesadas, aparecen grupos separados.

#### Procesamiento de imágenes

Algunas técnicas representan píxeles o regiones como vértices y utilizan árboles mínimos para segmentación.

#### Aproximaciones

Un MST puede formar parte de algoritmos aproximados para otros problemas, como algunas variantes del viajante.

---

### 3.6.27. Aplicaciones en robótica

En robótica, un MST puede utilizarse para construir una estructura de conexión global barata.

Ejemplos:

- conectar una red de sensores desplegados;
- elegir enlaces mínimos entre balizas;
- diseñar una red de comunicación entre robots;
- organizar puntos de interés;
- construir una estructura básica sobre un mapa topológico;
- reducir redundancia en un conjunto de conexiones;
- planificar una visita aproximada a múltiples regiones;
- crear jerarquías de agrupación espacial;
- seleccionar enlaces para una red de carga o mantenimiento.

Ejemplo conceptual:

```text
Robots o estaciones
        ↓
Grafo completo de conexiones posibles
        ↓
Peso = distancia, energía o coste
        ↓
Prim o Kruskal
        ↓
Red conectada de coste total mínimo
```

Debe recordarse que el MST no optimiza el tiempo de viaje entre cada pareja.

Puede producir rutas internas largas aunque el coste total de la infraestructura sea mínimo.

---

### 3.6.28. Ejemplo comparativo previsto

Para el futuro código del apartado se utilizará un grafo ponderado con suficientes aristas alternativas para mostrar:

- aristas seleccionadas;
- aristas rechazadas;
- ciclos evitados;
- cola de prioridad de Prim;
- componentes de Kruskal;
- coste acumulado;
- mismo resultado final por ambos algoritmos.

La comparación ideal tendrá dos procesos sobre el mismo grafo:

```text
Prim
    ↓
crece desde un origen

Kruskal
    ↓
fusiona componentes
```

Ambos deberán terminar con:

```text
|V| - 1 aristas
```

y el mismo coste mínimo.

El árbol concreto puede diferir si existen pesos repetidos.

---

### 3.6.29. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `06_arbol_expansion_minima_prim_kruskal.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.py)

El script está guardado en:

```text
Grafos/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.py
```

El mismo grafo ponderado se utiliza para ejecutar **Prim** y **Kruskal**. De esta forma, ambos algoritmos pueden compararse sobre exactamente las mismas conexiones y los mismos pesos.

El script realiza las siguientes tareas:

1. crea un grafo no dirigido, conexo y ponderado;
2. valida que el problema admita un único árbol de expansión;
3. ejecuta Prim desde el vértice `A`;
4. mantiene las claves, padres y cola de prioridad de Prim;
5. ejecuta Kruskal sobre las aristas ordenadas;
6. utiliza Union-Find para gestionar las componentes;
7. registra las aristas seleccionadas y rechazadas;
8. calcula el coste acumulado;
9. comprueba que ambos algoritmos obtienen `|V| - 1` aristas;
10. compara los resultados con NetworkX;
11. crea un estado final común para contrastar ambos procesos.

En este apartado solo se hace referencia al script que crea el grafo y calcula los árboles de expansión mínima. No se incluye el código encargado de dibujar la animación.

#### Creación del grafo ponderado

La función `crear_grafo_mst()` construye el grafo no dirigido:

```python
def crear_grafo_mst():
    """
    Crea un grafo no dirigido y ponderado para comparar Prim y Kruskal.

    Todos los pesos son distintos. Por tanto, el árbol de expansión
    mínima es único y ambos algoritmos deben seleccionar exactamente
    las mismas aristas, aunque lo hagan en un orden diferente.
    """

    grafo = nx.Graph()

    grafo.add_weighted_edges_from([
        ("E", "F", 1),
        ("B", "C", 2),
        ("F", "G", 3),
        ("A", "C", 4),
        ("H", "I", 5),
        ("C", "D", 6),
        ("G", "I", 7),
        ("B", "E", 8),
        ("I", "J", 9),

        ("C", "E", 10),
        ("D", "F", 11),
        ("F", "H", 12),
        ("A", "B", 13),
        ("D", "G", 15),
        ("E", "H", 16),
        ("C", "F", 17),
        ("F", "I", 18),
        ("A", "D", 19),
        ("H", "J", 20),
        ("G", "J", 21),
    ])

    return grafo
```

El grafo contiene diez vértices:

```text
A, B, C, D, E, F, G, H, I, J
```

y veinte conexiones posibles.

Todos los pesos son distintos. Por ello, el árbol de expansión mínima es único: Prim y Kruskal deben terminar seleccionando exactamente las mismas aristas, aunque puedan hacerlo en distinto orden.

Las nueve aristas de menor peso no forman ciclos y conectan los diez vértices:

```text
E—F = 1
B—C = 2
F—G = 3
A—C = 4
H—I = 5
C—D = 6
G—I = 7
B—E = 8
I—J = 9
```

#### Validación del grafo

La función `validar_grafo_mst()` comprueba las condiciones del problema clásico:

```python
def validar_grafo_mst(grafo):
    """
    Comprueba las condiciones del problema clásico de MST.
    """

    if grafo.is_directed():
        raise ValueError(
            "Prim y Kruskal se aplican aquí a un grafo no dirigido."
        )

    if grafo.number_of_nodes() == 0:
        raise ValueError("El grafo no puede estar vacío.")

    if not nx.is_connected(grafo):
        raise ValueError(
            "El grafo debe ser conexo para obtener un único árbol "
            "de expansión. En otro caso se obtendría un bosque."
        )
```

Se exige que el grafo sea:

- no dirigido;
- no vacío;
- conexo.

Si el grafo no fuese conexo, no existiría un único árbol que abarcase todos los vértices. En ese caso habría que calcular un bosque de expansión mínima.

---

#### Cola visible de Prim

Prim utiliza internamente un montículo que puede conservar entradas antiguas. La función `crear_cola_visible_prim()` genera una versión limpia para cada estado:

```python
def crear_cola_visible_prim(
    grafo,
    incluidos,
    claves,
    padres,
):
    """
    Construye una cola limpia con la mejor conexión de cada vértice externo.

    El montículo interno puede contener entradas antiguas. Para visualizar
    Prim se muestra únicamente la mejor arista actual de cada vértice que
    todavía no ha sido incluido.
    """

    cola = []

    for destino in grafo.nodes():
        if destino in incluidos:
            continue

        padre = padres.get(destino)
        clave = claves.get(destino, float("inf"))

        if padre is not None and clave != float("inf"):
            cola.append((clave, padre, destino))

    return sorted(cola)
```

Cada entrada tiene la forma:

```text
(clave, padre, destino)
```

La `clave` no representa una distancia acumulada desde el origen. Representa el peso de la arista más barata conocida que conecta el vértice externo con el árbol actual.

Esta diferencia permite comparar Prim con Dijkstra:

```text
Dijkstra → prioridad = distancia acumulada desde el origen
Prim     → prioridad = peso de la conexión más barata con el árbol
```

#### Registro de estados de Prim

La función `crear_estado_prim()` almacena una copia independiente de cada paso:

```python
def crear_estado_prim(
    grafo,
    incluidos,
    seleccionadas,
    rechazadas,
    claves,
    padres,
    coste_total,
    mensaje,
    actual=None,
    arista_activa=None,
    accion=None,
):
    """
    Crea una copia independiente de un estado de Prim.
    """

    return {
        "algorithm": "prim",
        "included": set(incluidos),
        "selected_edges": list(seleccionadas),
        "rejected_edges": list(rechazadas),
        "keys": dict(claves),
        "parents": dict(padres),
        "priority_queue": crear_cola_visible_prim(
            grafo=grafo,
            incluidos=incluidos,
            claves=claves,
            padres=padres,
        ),
        "current_node": actual,
        "active_edge": arista_activa,
        "action": accion,
        "total_cost": coste_total,
        "message": mensaje,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `included` | Vértices incorporados al árbol |
| `selected_edges` | Aristas seleccionadas |
| `rejected_edges` | Entradas obsoletas o descartadas |
| `keys` | Mejor peso conocido para conectar cada vértice |
| `parents` | Vértice que proporciona esa conexión |
| `priority_queue` | Frontera visible ordenada |
| `current_node` | Vértice actual |
| `active_edge` | Arista examinada |
| `action` | Tipo de paso |
| `total_cost` | Coste acumulado |
| `message` | Explicación del estado |

#### Ejecución de Prim

La función principal de Prim es `ejecutar_prim_por_pasos()`:

```python
def ejecutar_prim_por_pasos(
    grafo,
    inicio,
):
    """
    Ejecuta Prim con una cola de prioridad y registra sus estados.

    La clave de un vértice es el peso de la arista más barata conocida
    que lo conecta con el árbol actual. No es una distancia acumulada.
    """

    validar_grafo_mst(grafo)

    if inicio not in grafo:
        raise ValueError(
            f"El vértice inicial {inicio!r} no existe en el grafo."
        )

    incluidos = {inicio}
    seleccionadas = []
    rechazadas = []
    coste_total = 0

    claves = {
        nodo: float("inf")
        for nodo in grafo.nodes()
    }
    padres = {
        nodo: None
        for nodo in grafo.nodes()
    }

    claves[inicio] = 0

    # Entradas internas: (peso, origen, destino).
    cola = []
    estados = []

    estados.append(
        crear_estado_prim(
            grafo=grafo,
            incluidos=incluidos,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            claves=claves,
            padres=padres,
            coste_total=coste_total,
            actual=inicio,
            accion="initial",
            mensaje=(
                f"Prim comienza en {inicio}. El árbol contiene un único "
                "vértice y todavía no tiene aristas."
            ),
        )
    )

    # Inicializa la frontera del vértice de inicio.
    for vecino in sorted(grafo.neighbors(inicio)):
        peso = grafo[inicio][vecino].get("weight", 1)

        if peso < claves[vecino]:
            claves[vecino] = peso
            padres[vecino] = inicio
            heapq.heappush(
                cola,
                (peso, inicio, vecino),
            )

            estados.append(
                crear_estado_prim(
                    grafo=grafo,
                    incluidos=incluidos,
                    seleccionadas=seleccionadas,
                    rechazadas=rechazadas,
                    claves=claves,
                    padres=padres,
                    coste_total=coste_total,
                    actual=inicio,
                    arista_activa=(inicio, vecino),
                    accion="frontier_update",
                    mensaje=(
                        f"{inicio}—{vecino} entra en la frontera con "
                        f"peso {peso}. La clave de {vecino} pasa a {peso}."
                    ),
                )
            )

    while cola and len(incluidos) < grafo.number_of_nodes():
        peso, origen, destino = heapq.heappop(cola)

        es_entrada_valida = (
            destino not in incluidos
            and padres[destino] == origen
            and claves[destino] == peso
        )

        if not es_entrada_valida:
            rechazadas.append((origen, destino))

            estados.append(
                crear_estado_prim(
                    grafo=grafo,
                    incluidos=incluidos,
                    seleccionadas=seleccionadas,
                    rechazadas=rechazadas,
                    claves=claves,
                    padres=padres,
                    coste_total=coste_total,
                    actual=destino,
                    arista_activa=(origen, destino),
                    accion="stale",
                    mensaje=(
                        f"Se descarta {origen}—{destino} con peso {peso}: "
                        "la entrada está obsoleta o su destino ya está "
                        "incluido en el árbol."
                    ),
                )
            )
            continue

        incluidos.add(destino)
        seleccionadas.append((origen, destino))
        coste_total += peso

        estados.append(
            crear_estado_prim(
                grafo=grafo,
                incluidos=incluidos,
                seleccionadas=seleccionadas,
                rechazadas=rechazadas,
                claves=claves,
                padres=padres,
                coste_total=coste_total,
                actual=destino,
                arista_activa=(origen, destino),
                accion="accepted",
                mensaje=(
                    f"Prim selecciona {origen}—{destino} con peso {peso}. "
                    f"{destino} se incorpora al árbol y el coste acumulado "
                    f"pasa a {coste_total}."
                ),
            )
        )

        # Actualiza las mejores conexiones de los vértices externos.
        for vecino in sorted(grafo.neighbors(destino)):
            if vecino in incluidos:
                continue

            peso_vecino = grafo[destino][vecino].get("weight", 1)
            clave_anterior = claves[vecino]

            if peso_vecino < clave_anterior:
                claves[vecino] = peso_vecino
                padres[vecino] = destino

                heapq.heappush(
                    cola,
                    (peso_vecino, destino, vecino),
                )

                estados.append(
                    crear_estado_prim(
                        grafo=grafo,
                        incluidos=incluidos,
                        seleccionadas=seleccionadas,
                        rechazadas=rechazadas,
                        claves=claves,
                        padres=padres,
                        coste_total=coste_total,
                        actual=destino,
                        arista_activa=(destino, vecino),
                        accion="frontier_update",
                        mensaje=(
                            f"Mejora la conexión de {vecino}: su clave "
                            f"pasa de {clave_anterior} a {peso_vecino} y "
                            f"su padre pasa a ser {destino}."
                        ),
                    )
                )
            else:
                estados.append(
                    crear_estado_prim(
                        grafo=grafo,
                        incluidos=incluidos,
                        seleccionadas=seleccionadas,
                        rechazadas=rechazadas,
                        claves=claves,
                        padres=padres,
                        coste_total=coste_total,
                        actual=destino,
                        arista_activa=(destino, vecino),
                        accion="no_improvement",
                        mensaje=(
                            f"{destino}—{vecino} pesa {peso_vecino}; "
                            f"no mejora la clave actual de {vecino} "
                            f"({clave_anterior})."
                        ),
                    )
                )

    if len(incluidos) != grafo.number_of_nodes():
        raise RuntimeError(
            "Prim no pudo abarcar todos los vértices."
        )

    estados.append(
        crear_estado_prim(
            grafo=grafo,
            incluidos=incluidos,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            claves=claves,
            padres=padres,
            coste_total=coste_total,
            actual=None,
            accion="finished",
            mensaje=(
                "Prim ha terminado: todos los vértices están incluidos, "
                f"se han seleccionado {len(seleccionadas)} aristas y el "
                f"coste total es {coste_total}."
            ),
        )
    )

    return {
        "states": estados,
        "edges": seleccionadas,
        "rejected_edges": rechazadas,
        "total_cost": coste_total,
        "parents": padres,
        "keys": claves,
    }
```

El algoritmo comienza en:

```text
A
```

Inicialmente:

```text
incluidos = {A}
coste total = 0
```

Prim introduce en la frontera las aristas que conectan `A` con vértices externos.

Cuando extrae una entrada del montículo, comprueba que siga siendo válida:

```python
es_entrada_valida = (
    destino not in incluidos
    and padres[destino] == origen
    and claves[destino] == peso
)
```

Si la entrada es válida:

- se incorpora el vértice de destino;
- se selecciona la arista;
- se suma su peso;
- se actualizan las conexiones de los vértices externos.

Si aparece una conexión más barata hacia un vecino:

```python
if peso_vecino < clave_anterior:
```

se actualizan:

```python
claves[vecino] = peso_vecino
padres[vecino] = destino
```

Prim termina cuando todos los vértices están incluidos.

El orden de selección del ejemplo es:

```text
A—C
C—B
C—D
B—E
E—F
F—G
G—I
I—H
I—J
```

El coste acumulado evoluciona así:

```text
4 → 6 → 12 → 20 → 21 → 24 → 31 → 36 → 45
```

---

#### Estructura Union-Find

Kruskal utiliza la clase `UnionFind` para saber si dos vértices pertenecen a la misma componente:

```python
class UnionFind:
    """
    Estructura de conjuntos disjuntos con compresión de caminos y rango.
    """

    def __init__(self, elementos):
        self.parent = {
            elemento: elemento
            for elemento in elementos
        }
        self.rank = {
            elemento: 0
            for elemento in elementos
        }

    def find(self, elemento):
        """
        Devuelve el representante de la componente de ``elemento``.
        """

        if self.parent[elemento] != elemento:
            self.parent[elemento] = self.find(
                self.parent[elemento]
            )

        return self.parent[elemento]

    def union(self, primero, segundo):
        """
        Une dos componentes. Devuelve False si ya eran la misma.
        """

        raiz_primera = self.find(primero)
        raiz_segunda = self.find(segundo)

        if raiz_primera == raiz_segunda:
            return False

        if self.rank[raiz_primera] < self.rank[raiz_segunda]:
            raiz_primera, raiz_segunda = (
                raiz_segunda,
                raiz_primera,
            )

        self.parent[raiz_segunda] = raiz_primera

        if self.rank[raiz_primera] == self.rank[raiz_segunda]:
            self.rank[raiz_primera] += 1

        return True

    def obtener_componentes(self):
        """
        Devuelve las componentes actuales como listas ordenadas.
        """

        grupos = {}

        for elemento in self.parent:
            raiz = self.find(elemento)
            grupos.setdefault(raiz, []).append(elemento)

        componentes = [
            tuple(sorted(grupo))
            for grupo in grupos.values()
        ]

        return sorted(componentes)

    def obtener_mapa_canonico(self):
        """
        Asigna a cada vértice la menor etiqueta de su componente.

        Se usa para que la representación visual sea estable y legible.
        """

        mapa = {}

        for componente in self.obtener_componentes():
            etiqueta = min(componente)

            for nodo in componente:
                mapa[nodo] = etiqueta

        return mapa
```

La estructura implementa:

```text
find(x)
union(x, y)
```

y utiliza:

- compresión de caminos;
- unión por rango.

La operación:

```python
find(u) == find(v)
```

indica que `u` y `v` ya están conectados. Añadir su arista formaría un ciclo.

La función `obtener_componentes()` permite observar cómo el bosque inicial se va fusionando.

#### Ordenación de las aristas

Kruskal examina las aristas de menor a mayor peso:

```python
def obtener_aristas_ordenadas(grafo):
    """
    Devuelve las aristas en orden ascendente de peso.

    Las etiquetas de los extremos se normalizan para que el desempate sea
    determinista, aunque en este ejemplo todos los pesos son distintos.
    """

    aristas = []

    for origen, destino, datos in grafo.edges(data=True):
        primero, segundo = sorted((origen, destino))

        aristas.append(
            (
                datos.get("weight", 1),
                primero,
                segundo,
            )
        )

    return sorted(aristas)
```

La representación utilizada es:

```text
(peso, extremo menor, extremo mayor)
```

La normalización de los extremos hace que el orden sea determinista.

#### Registro de estados de Kruskal

La función `crear_estado_kruskal()` almacena el bosque actual:

```python
def crear_estado_kruskal(
    union_find,
    aristas_ordenadas,
    seleccionadas,
    rechazadas,
    coste_total,
    procesadas,
    mensaje,
    arista_activa=None,
    indice_activo=None,
    accion=None,
):
    """
    Crea una copia independiente de un estado de Kruskal.
    """

    return {
        "algorithm": "kruskal",
        "component_map": union_find.obtener_mapa_canonico(),
        "components": union_find.obtener_componentes(),
        "sorted_edges": list(aristas_ordenadas),
        "selected_edges": list(seleccionadas),
        "rejected_edges": list(rechazadas),
        "total_cost": coste_total,
        "processed_count": procesadas,
        "active_edge": arista_activa,
        "active_edge_index": indice_activo,
        "action": accion,
        "message": mensaje,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `component_map` | Componente asignada a cada vértice |
| `components` | Lista de componentes actuales |
| `sorted_edges` | Aristas ordenadas por peso |
| `selected_edges` | Aristas aceptadas |
| `rejected_edges` | Aristas rechazadas por ciclo |
| `total_cost` | Coste acumulado |
| `processed_count` | Número de aristas examinadas |
| `active_edge` | Arista actual |
| `active_edge_index` | Posición dentro de la lista |
| `action` | Aceptación o rechazo |
| `message` | Explicación del paso |

#### Ejecución de Kruskal

La función principal de Kruskal es `ejecutar_kruskal_por_pasos()`:

```python
def ejecutar_kruskal_por_pasos(grafo):
    """
    Ejecuta Kruskal mediante Union-Find y registra todos los pasos.
    """

    validar_grafo_mst(grafo)

    aristas_ordenadas = obtener_aristas_ordenadas(grafo)
    union_find = UnionFind(grafo.nodes())

    seleccionadas = []
    rechazadas = []
    coste_total = 0
    estados = []

    estados.append(
        crear_estado_kruskal(
            union_find=union_find,
            aristas_ordenadas=aristas_ordenadas,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            coste_total=coste_total,
            procesadas=0,
            accion="initial",
            mensaje=(
                "Kruskal comienza con una componente independiente por "
                "vértice y las aristas ordenadas de menor a mayor peso."
            ),
        )
    )

    for indice, (peso, origen, destino) in enumerate(
        aristas_ordenadas
    ):
        raiz_origen = union_find.find(origen)
        raiz_destino = union_find.find(destino)

        if raiz_origen != raiz_destino:
            union_find.union(origen, destino)
            seleccionadas.append((origen, destino))
            coste_total += peso
            accion = "accepted"

            mensaje = (
                f"Kruskal selecciona {origen}—{destino} con peso {peso}: "
                "sus extremos pertenecían a componentes diferentes. "
                f"El coste acumulado pasa a {coste_total}."
            )
        else:
            rechazadas.append((origen, destino))
            accion = "rejected"

            mensaje = (
                f"Kruskal rechaza {origen}—{destino} con peso {peso}: "
                "sus extremos ya pertenecen a la misma componente y "
                "la arista formaría un ciclo."
            )

        estados.append(
            crear_estado_kruskal(
                union_find=union_find,
                aristas_ordenadas=aristas_ordenadas,
                seleccionadas=seleccionadas,
                rechazadas=rechazadas,
                coste_total=coste_total,
                procesadas=indice + 1,
                arista_activa=(origen, destino),
                indice_activo=indice,
                accion=accion,
                mensaje=mensaje,
            )
        )

        if len(seleccionadas) == grafo.number_of_nodes() - 1:
            break

    estados.append(
        crear_estado_kruskal(
            union_find=union_find,
            aristas_ordenadas=aristas_ordenadas,
            seleccionadas=seleccionadas,
            rechazadas=rechazadas,
            coste_total=coste_total,
            procesadas=(
                estados[-1]["processed_count"]
                if estados
                else 0
            ),
            accion="finished",
            mensaje=(
                "Kruskal ha terminado: todas las componentes se han "
                f"fusionado, se han seleccionado {len(seleccionadas)} "
                f"aristas y el coste total es {coste_total}."
            ),
        )
    )

    return {
        "states": estados,
        "edges": seleccionadas,
        "rejected_edges": rechazadas,
        "total_cost": coste_total,
        "components": union_find.obtener_componentes(),
    }
```

Inicialmente existe una componente por vértice:

```text
{A} {B} {C} {D} {E} {F} {G} {H} {I} {J}
```

Para cada arista ordenada se calculan los representantes:

```python
raiz_origen = union_find.find(origen)
raiz_destino = union_find.find(destino)
```

Si son distintos:

```python
if raiz_origen != raiz_destino:
```

la arista se acepta y las componentes se fusionan.

Si son iguales, la arista se rechaza porque cerraría un ciclo.

El algoritmo se detiene cuando se han seleccionado:

```text
|V| - 1 = 9
```

aristas.

En este ejemplo, las primeras nueve aristas ordenadas ya conectan todos los vértices sin formar ciclos. Por ello, Kruskal no necesita examinar las once aristas restantes.

El orden de selección de Kruskal es:

```text
E—F
B—C
F—G
A—C
H—I
C—D
G—I
B—E
I—J
```

---

#### Normalización y comparación de árboles

Como el grafo es no dirigido, una arista:

```text
A—C
```

es equivalente a:

```text
C—A
```

La función `normalizar_conjunto_aristas()` elimina esa diferencia de orientación:

```python
def normalizar_conjunto_aristas(aristas):
    """
    Normaliza una colección para comparar árboles no dirigidos.
    """

    return {
        normalizar_arista(origen, destino)
        for origen, destino in aristas
    }
```

La comprobación con NetworkX se realiza mediante:

```python
def comprobar_con_networkx(
    grafo,
    resultado_prim,
    resultado_kruskal,
):
    """
    Compara Prim y Kruskal con el MST calculado por NetworkX.
    """

    mst_networkx = nx.minimum_spanning_tree(
        grafo,
        algorithm="kruskal",
        weight="weight",
    )

    aristas_networkx = list(mst_networkx.edges())
    coste_networkx = mst_networkx.size(weight="weight")

    aristas_prim = normalizar_conjunto_aristas(
        resultado_prim["edges"]
    )
    aristas_kruskal = normalizar_conjunto_aristas(
        resultado_kruskal["edges"]
    )
    aristas_nx = normalizar_conjunto_aristas(
        aristas_networkx
    )

    return {
        "prim_cost_match": (
            resultado_prim["total_cost"] == coste_networkx
        ),
        "kruskal_cost_match": (
            resultado_kruskal["total_cost"] == coste_networkx
        ),
        "prim_edges_match": aristas_prim == aristas_nx,
        "kruskal_edges_match": aristas_kruskal == aristas_nx,
        "same_cost": (
            resultado_prim["total_cost"]
            == resultado_kruskal["total_cost"]
        ),
        "same_edges": aristas_prim == aristas_kruskal,
        "networkx_edges": aristas_networkx,
        "networkx_cost": coste_networkx,
    }
```

Se verifica que:

- el coste de Prim coincide con NetworkX;
- el coste de Kruskal coincide con NetworkX;
- las aristas de Prim coinciden con el MST de referencia;
- las aristas de Kruskal coinciden con el MST de referencia;
- Prim y Kruskal tienen el mismo coste;
- Prim y Kruskal seleccionan las mismas aristas.

#### Estado final comparativo

La función `crear_estado_comparacion()` construye el resumen común:

```python
def crear_estado_comparacion(
    grafo,
    resultado_prim,
    resultado_kruskal,
    comprobacion,
):
    """
    Crea el estado final que resume ambos algoritmos.
    """

    aristas_prim_normalizadas = normalizar_conjunto_aristas(
        resultado_prim["edges"]
    )
    aristas_kruskal_normalizadas = normalizar_conjunto_aristas(
        resultado_kruskal["edges"]
    )

    comunes_normalizadas = (
        aristas_prim_normalizadas
        & aristas_kruskal_normalizadas
    )

    aristas_comunes = []

    for origen, destino in resultado_prim["edges"]:
        if normalizar_arista(origen, destino) in comunes_normalizadas:
            aristas_comunes.append((origen, destino))

    aristas_comunes_ponderadas = sorted(
        (
            grafo[origen][destino].get("weight", 1),
            min(origen, destino),
            max(origen, destino),
        )
        for origen, destino in aristas_comunes
    )

    return {
        "algorithm": "comparison",
        "prim_edges": list(resultado_prim["edges"]),
        "kruskal_edges": list(resultado_kruskal["edges"]),
        "common_edges": aristas_comunes,
        "weighted_common_edges": aristas_comunes_ponderadas,
        "prim_cost": resultado_prim["total_cost"],
        "kruskal_cost": resultado_kruskal["total_cost"],
        "same_cost": comprobacion["same_cost"],
        "same_edges": comprobacion["same_edges"],
        "message": (
            "Comparación final: Prim y Kruskal han construido el mismo "
            f"árbol único con {len(aristas_comunes)} aristas y coste "
            f"{resultado_prim['total_cost']}."
        ),
    }
```

Este estado contiene:

- aristas de Prim;
- aristas de Kruskal;
- aristas comunes;
- pesos de las aristas comunes;
- coste de ambos algoritmos;
- comprobación de igualdad.

#### Resultado final

Los dos algoritmos obtienen:

| Arista | Peso |
|---|---:|
| E—F | 1 |
| B—C | 2 |
| F—G | 3 |
| A—C | 4 |
| H—I | 5 |
| C—D | 6 |
| G—I | 7 |
| B—E | 8 |
| I—J | 9 |

Número de vértices:

```text
10
```

Número de aristas del árbol:

```text
10 - 1 = 9
```

Coste total:

```text
1 + 2 + 3 + 4 + 5 + 6 + 7 + 8 + 9 = 45
```

> **Idea clave:**  
> Prim construye un árbol conectado desde `A`, mientras que Kruskal fusiona componentes independientes. Las estrategias son diferentes, pero ambas obtienen el mismo árbol de expansión mínima único.

---

### 3.6.30. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `06_arbol_expansion_minima_prim_kruskal.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.png)

![Comparación final de Prim y Kruskal](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/06_arbol_expansion_minima_prim_kruskal.png)

La imagen presenta la comparación final entre ambos algoritmos.

A la izquierda aparecen dos tarjetas resumen:

```text
Prim    → 9 aristas, coste 45
Kruskal → 9 aristas, coste 45
```

En el grafo:

- las aristas grises pertenecen al grafo original, pero no al MST;
- las aristas verdes forman el árbol de expansión mínima;
- todos los vértices aparecen conectados;
- no existe ningún ciclo en las aristas verdes.

Debajo del grafo se muestran las nueve aristas del árbol ordenadas por peso:

```text
E—F, B—C, F—G, A—C, H—I, C—D, G—I, B—E, I—J
```

El resumen confirma:

```text
Mismo coste: sí
Mismas aristas: sí
Vértices: 10
Aristas del MST: 9
```

La imagen permite observar que el MST conserva solo nueve de las veinte conexiones originales. Las once aristas restantes son redundantes para mantener la conectividad y aumentarían el coste total.

> **Interpretación:**  
> Prim y Kruskal siguen procesos distintos, pero los pesos únicos obligan a que ambos terminen en el mismo árbol mínimo de coste `45`.

---

### 3.6.31. Vídeo o demostración visual

[06_arbol_expansion_minima_prim_kruskal.webm](https://github.com/user-attachments/assets/2ab1dcd7-7bc7-4cbd-a60e-a9e8e0181558)

El vídeo muestra la animación completa desde el inicio de Prim hasta la comparación final con Kruskal.

#### Primera fase: Prim

Durante la fase de Prim se observa:

1. la selección de `A` como vértice inicial;
2. la incorporación de las primeras aristas a la frontera;
3. la asignación de claves y padres;
4. la evolución de la cola de prioridad;
5. la extracción de la conexión más barata;
6. la incorporación de un nuevo vértice;
7. la selección progresiva de aristas;
8. la actualización de claves;
9. el descarte de entradas obsoletas cuando corresponda;
10. el crecimiento de un único árbol conectado;
11. la actualización del coste acumulado;
12. la finalización al incluir los diez vértices.

Las tarjetas de Prim muestran:

```text
clave = peso de la mejor conexión conocida
padre = vértice que proporciona esa conexión
```

El panel inferior representa la frontera ordenada por peso.

#### Segunda fase: Kruskal

Durante la fase de Kruskal se observa:

1. una componente independiente por vértice;
2. la lista de aristas ordenadas;
3. el examen de la arista de menor peso;
4. la consulta de los representantes con `find`;
5. la aceptación de una arista entre componentes diferentes;
6. la fusión de componentes mediante `union`;
7. el cambio de las etiquetas de componente;
8. el rechazo de una arista si formase un ciclo;
9. la evolución del bosque;
10. la formación de una única componente;
11. la parada al seleccionar nueve aristas.

El panel inferior permite reconocer:

```text
aristas pendientes
arista actual
aristas aceptadas
aristas rechazadas
```

#### Tercera fase: comparación

La animación termina mostrando simultáneamente:

```text
Prim:    9 aristas y coste 45
Kruskal: 9 aristas y coste 45
```

Las aristas comunes se resaltan como árbol de expansión mínima y aparecen ordenadas en la zona inferior.

La comparación visual resume la diferencia fundamental:

```text
Prim
→ hace crecer un árbol conectado desde un vértice inicial

Kruskal
→ construye un bosque y fusiona componentes
```

Aunque el orden de selección es diferente, ambos producen:

```text
E—F
B—C
F—G
A—C
H—I
C—D
G—I
B—E
I—J
```

con coste total:

```text
45
```

> **Idea visual principal:**  
> Prim toma decisiones desde la frontera del árbol actual. Kruskal toma decisiones globales sobre las aristas ordenadas. Ambos conservan la conectividad, evitan ciclos y terminan con `|V| - 1` aristas.

---

### 3.6.32. Complejidad de Prim

La complejidad depende de la representación.

#### Matriz de adyacencia

Buscar el siguiente vértice mínimo puede requerir recorrer todos los vértices.

Complejidad:

```text
O(V²)
```

Puede ser adecuada para grafos densos.

#### Lista de adyacencia y montículo binario

Las aristas se insertan y extraen de una cola de prioridad.

Complejidad habitual:

```text
O(E log V)
```

También puede expresarse como:

```text
O(E log E)
```

en una implementación basada directamente en aristas.

#### Montículo de Fibonacci

Complejidad teórica:

```text
O(E + V log V)
```

aunque su implementación es más compleja y no siempre resulta ventajosa en la práctica.

---

### 3.6.33. Complejidad de Kruskal

La operación dominante suele ser ordenar las aristas:

```text
O(E log E)
```

Como:

```text
E ≤ V²
```

también puede relacionarse con:

```text
O(E log V)
```

Las operaciones de Union-Find tienen coste amortizado:

```text
O(α(V))
```

por operación con compresión de caminos y unión por rango.

Por tanto, la ordenación domina el coste total.

Memoria aproximada:

```text
O(V + E)
```

contando la lista de aristas y Union-Find.

---

### 3.6.34. Grafos no conexos y bosque de expansión mínima

Si el grafo no es conexo, no existe un árbol que abarque todos los vértices.

Ejemplo:

```text
A — B — C

D — E

F
```

Hay tres componentes.

El resultado apropiado es un **bosque de expansión mínima**.

Cada componente conexa recibe su propio árbol mínimo.

Kruskal produce este bosque de forma natural si procesa todas las aristas.

Prim debe ejecutarse nuevamente desde un vértice no visitado de cada componente.

Número de árboles del bosque:

```text
número de componentes conexas
```

Número total de aristas:

```text
|V| - número de componentes
```

---

### 3.6.35. Pesos negativos, cero y repetidos

A diferencia de Dijkstra, Prim y Kruskal pueden trabajar con pesos negativos.

Una arista negativa es especialmente atractiva porque reduce el coste total.

Ejemplo:

```text
A —(-3)— B
```

No existe el problema de recorrer un ciclo negativo repetidamente, porque un árbol no contiene ciclos.

#### Pesos iguales a cero

También son válidos.

#### Pesos repetidos

Pueden generar varios MST.

#### Bucles

Una arista:

```text
A — A
```

no sirve para conectar vértices distintos y debe ignorarse.

#### Aristas paralelas

Si existen varias conexiones entre los mismos extremos, puede seleccionarse la de menor coste, siempre respetando la estructura del grafo.

---

### 3.6.36. Correctitud intuitiva de Prim

Prim mantiene un conjunto conectado:

```text
S
```

En cada paso selecciona la arista más barata que cruza el corte:

```text
(S, V - S)
```

Por la propiedad del corte, esa arista es segura.

Al añadirla:

- el árbol sigue siendo conexo;
- no aparece un ciclo porque el nuevo extremo estaba fuera;
- la solución parcial puede ampliarse hasta un MST.

Tras incorporar todos los vértices, se obtiene un árbol de expansión mínima.

---

### 3.6.37. Correctitud intuitiva de Kruskal

Kruskal mantiene un bosque.

Cada componente del bosque forma parte de alguna posible solución mínima.

Cuando examina una arista:

```text
u — v
```

si `u` y `v` pertenecen a componentes diferentes, la arista más barata disponible que las conecta es segura por la propiedad del corte.

Si ya pertenecen a la misma componente, añadirla formaría un ciclo.

La arista se rechaza.

Al terminar, todas las componentes se han fusionado y el bosque se convierte en un MST.

---

### 3.6.38. Errores comunes

| Error | Consecuencia |
|---|---|
| Confundir MST con camino mínimo | Se interpreta incorrectamente el objetivo |
| Sumar distancias desde un origen en Prim | Se implementa algo parecido a Dijkstra |
| Añadir la arista global más barata en Prim | Puede no pertenecer a la frontera |
| No descartar aristas obsoletas en Prim | Se pueden formar ciclos |
| No ordenar las aristas en Kruskal | Se pierde la estrategia voraz |
| No utilizar una estructura de componentes | La detección de ciclos es ineficiente |
| Añadir una arista entre vértices ya conectados | Se forma un ciclo |
| Detenerse antes de `V - 1` aristas | El resultado puede quedar desconectado |
| Añadir más de `V - 1` aristas | El resultado contiene ciclos |
| Suponer que el MST siempre es único | Los empates pueden producir varias soluciones |
| Rechazar pesos negativos | Los MST sí admiten pesos negativos |
| Ejecutar Prim una sola vez en un grafo no conexo | Solo se cubre una componente |
| Confundir coste total de red con distancias internas | El MST no minimiza cada ruta |
| Usar un grafo dirigido sin adaptación | El problema clásico no se aplica directamente |
| Ignorar bucles | Pueden introducirse aristas inútiles |
| No verificar la conectividad | Puede afirmarse erróneamente que existe un árbol global |

---

### 3.6.39. Relación con navegación y mapas

Un grafo de navegación puede contener muchas conexiones redundantes.

Un MST puede reducirlo a una estructura básica conectada.

Sin embargo, eliminar todas las aristas adicionales puede ser una mala decisión para navegación real.

Una red con forma de árbol:

- no tiene rutas alternativas;
- es vulnerable a la eliminación de una arista;
- puede producir trayectos largos;
- puede concentrar tráfico;
- carece de redundancia.

Por tanto, un MST puede servir como:

- estructura inicial;
- esqueleto de conectividad;
- referencia de coste mínimo;
- herramienta de reducción;
- base para añadir después enlaces redundantes.

No siempre debe utilizarse como red final.

---

### 3.6.40. Relación con Graph SLAM

Un grafo de poses de SLAM contiene:

- vértices que representan poses;
- aristas que representan restricciones;
- ciclos que aportan información de cierre.

Eliminar todas las aristas hasta dejar un árbol reduciría el coste estructural, pero también eliminaría restricciones redundantes importantes para la optimización.

Especialmente, los cierres de bucle son fundamentales para corregir deriva.

Por eso un MST no sustituye al grafo completo de SLAM.

Puede utilizarse como:

- estructura de inicialización;
- esqueleto para recorrer el grafo;
- aproximación para ciertos cálculos;
- herramienta auxiliar para seleccionar una base conectada.

> En navegación se busca una red útil para desplazarse.  
> En Graph SLAM se busca una red de restricciones útil para estimar poses.  
> En un MST se busca minimizar el coste total de conexión.

---

### 3.6.41. Resumen del apartado

Ideas principales:

- Un árbol de expansión contiene todos los vértices.
- Debe ser conexo y no contener ciclos.
- Tiene exactamente `|V| - 1` aristas.
- Un MST minimiza la suma de pesos.
- No minimiza necesariamente las rutas entre cada par.
- El problema clásico utiliza grafos no dirigidos y conexos.
- Puede haber varios MST con el mismo coste.
- Con pesos distintos, el MST es único.
- La propiedad del corte identifica aristas seguras.
- La propiedad del ciclo permite descartar aristas pesadas.
- Prim hace crecer un único árbol.
- Prim selecciona la arista de frontera más barata.
- Prim puede utilizar una cola de prioridad.
- La prioridad de Prim no es una distancia acumulada.
- Kruskal ordena globalmente las aristas.
- Kruskal mantiene un bosque de componentes.
- Union-Find detecta si una arista formaría un ciclo.
- Prim y Kruskal obtienen el mismo coste mínimo.
- En un grafo no conexo se obtiene un bosque mínimo.
- Los pesos negativos y cero son válidos.
- Los empates pueden producir soluciones diferentes.
- El MST se aplica al diseño de redes.
- En robótica puede ayudar a conectar sensores, estaciones o robots.
- Un MST no debe confundirse con una red de navegación robusta.
- Un árbol no sustituye las restricciones redundantes de Graph SLAM.

---

### 3.6.42. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, pesos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Trabaja principalmente con grafos no dirigidos y ponderados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce árboles, ciclos y conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Prim puede usar adyacencias y Kruskal una lista de aristas |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Permite comparar distancias acumuladas con coste global de red |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | A* busca un destino; Prim conecta todos los vértices |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#35-otros-algoritmos-de-caminos-mínimos) | Contrasta caminos mínimos con expansión mínima |
| [3.7. Union-Find y componentes conectadas](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | Union-Find es la estructura principal de Kruskal |
| [4.2. Grafos para navegación](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Un MST puede actuar como esqueleto de conectividad |
| [4.3. Grafos para planificación de movimiento](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Permite comparar coste de infraestructura y coste de trayectoria |
| [6.2. Pose Graph SLAM](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Un MST puede ser auxiliar, pero no sustituye cierres de bucle |

---

### 3.6.43. Siguiente lectura recomendada

Después de estudiar Prim y Kruskal, la lectura más directa es:

1. [3.7. Union-Find y componentes conectadas](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas)  
   Para profundizar en la estructura que utiliza Kruskal.

2. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar estructuras acíclicas dirigidas.

3. [4.2. Grafos para navegación]()

---

---

<a id="3-7-union-find-y-componentes-conectadas"></a>

## 3.7. Union-Find y componentes conectadas

Una **componente conectada** es un conjunto máximo de vértices de un grafo no dirigido en el que cualquier vértice puede alcanzar a cualquier otro mediante algún camino.

Si un grafo contiene varias componentes, no existe ningún camino entre vértices que pertenezcan a componentes diferentes.

Ejemplo:

```text
A — B — C

D — E

F
```

Este grafo tiene tres componentes conectadas:

```text
{A, B, C}
{D, E}
{F}
```

La estructura **Union-Find**, también llamada **Disjoint Set Union** o **DSU**, permite mantener conjuntos disjuntos y responder de forma eficiente a preguntas como:

```text
¿Pertenecen dos vértices a la misma componente?
¿Qué ocurre al añadir una nueva arista?
¿La nueva arista une dos componentes?
¿La nueva arista forma un ciclo?
```

Union-Find es especialmente importante en el algoritmo de Kruskal, pero también aparece en problemas de conectividad dinámica, agrupación, fusión de mapas y coordinación entre robots.

> **Idea principal:**  
> Las componentes conectadas describen qué partes de un grafo están comunicadas. Union-Find permite mantener y fusionar esas partes de forma muy eficiente cuando se añaden conexiones.

---

### 3.7.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC37["3.7. Union-Find y componentes conectadas"]

    SEC3 --> SEC37

    SEC37 --> CC["Componentes conectadas"]
    SEC37 --> SEARCH["Detección con BFS y DFS"]
    SEC37 --> UF["Estructura Union-Find"]
    SEC37 --> FIND["Operación find"]
    SEC37 --> UNION["Operación union"]
    SEC37 --> OPT["Optimizaciones"]
    SEC37 --> CYCLE["Detección de ciclos"]
    SEC37 --> DYN["Conectividad dinámica"]
    SEC37 --> ROB["Aplicaciones en robótica"]
    SEC37 --> CODE["Código, imagen y vídeo"]

    OPT --> PC["Compresión de caminos"]
    OPT --> RANK["Unión por rango o tamaño"]
    CYCLE --> KRUSKAL["Relación con Kruskal"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC37 section;
    class CC,SEARCH,UF,FIND,UNION,OPT,CYCLE,DYN,ROB,CODE,PC,RANK,KRUSKAL item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC37 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas" "Ir a 3.7. Union-Find y componentes conectadas"
    click CC "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#374-qué-es-una-componente-conectada" "Ir a componentes conectadas"
    click SEARCH "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#379-componentes-mediante-bfs-o-dfs" "Ir a detección con BFS o DFS"
    click UF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3713-estructura-union-find" "Ir a Union-Find"
    click FIND "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3716-operación-find" "Ir a find"
    click UNION "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3717-operación-union" "Ir a union"
    click OPT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3719-optimizaciones-de-union-find" "Ir a las optimizaciones"
    click CYCLE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3724-detección-de-ciclos-con-union-find" "Ir a detección de ciclos"
    click DYN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3728-conectividad-dinámica" "Ir a conectividad dinámica"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3732-aplicaciones-en-robótica" "Ir a aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3735-código-del-apartado" "Ir al código"
```

---

### 3.7.2. Objetivo del apartado

El objetivo de este apartado es comprender cómo se identifican las componentes conectadas y cómo Union-Find permite mantenerlas cuando se añaden aristas.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué es una componente conectada?
- ¿Qué significa que una componente sea máxima?
- ¿Qué diferencia existe entre un grafo conexo y uno no conexo?
- ¿Qué es un vértice aislado?
- ¿Cómo se calculan las componentes con BFS o DFS?
- ¿Qué diferencia existe entre componentes débiles y fuertes en grafos dirigidos?
- ¿Qué representa un conjunto disjunto?
- ¿Qué almacena el vector `parent`?
- ¿Qué devuelve la operación `find`?
- ¿Qué hace la operación `union`?
- ¿Cómo se detecta que dos vértices ya están conectados?
- ¿Cómo se determina si una arista formará un ciclo?
- ¿Qué es la compresión de caminos?
- ¿Qué es la unión por rango o por tamaño?
- ¿Por qué Union-Find es casi constante en la práctica?
- ¿Qué relación tiene con Kruskal?
- ¿Qué tipo de conectividad dinámica puede resolver?
- ¿Por qué eliminar aristas es más difícil?
- ¿Cómo puede aplicarse a mapas separados, fusión de grafos y multi-robot SLAM?

---

### 3.7.3. Motivación: identificar regiones separadas

Supongamos que un robot dispone de un mapa topológico con varias zonas.

```text
Zona 1:
Entrada — Pasillo — Cocina

Zona 2:
Garaje — Almacén

Zona 3:
Exterior
```

Si no existe ninguna conexión entre las zonas, el robot no puede desplazarse de una a otra.

Antes de planificar una ruta conviene responder:

```text
¿El origen y el destino pertenecen a la misma componente?
```

Si la respuesta es no, ningún algoritmo de caminos mínimos encontrará una ruta.

Las componentes conectadas también permiten detectar:

- mapas fragmentados;
- grupos de sensores aislados;
- robots sin comunicación con el resto;
- regiones separadas por obstáculos;
- subgrafos independientes;
- partes de un mapa todavía no fusionadas.

---

### 3.7.4. Qué es una componente conectada

Sea un grafo no dirigido:

```text
G = (V, E)
```

Una componente conectada es un subconjunto de vértices:

```text
C ⊆ V
```

tal que:

1. existe un camino entre cualquier par de vértices de `C`;
2. no puede añadirse ningún otro vértice de `V` manteniendo esa propiedad.

La segunda condición significa que la componente es **máxima**.

Ejemplo:

```text
A — B — C — D
```

El conjunto:

```text
{A, B, C}
```

es conectado, pero no es una componente máxima porque puede añadirse `D`.

La componente completa es:

```text
{A, B, C, D}
```

---

### 3.7.5. Grafo conexo y grafo no conexo

Un grafo es **conexo** si tiene una sola componente conectada.

```text
A — B
|   |
C — D
```

Todos los vértices pueden alcanzarse entre sí.

Un grafo es **no conexo** si tiene dos o más componentes.

```text
A — B — C

D — E

F
```

En este caso:

```text
número de componentes = 3
```

Un grafo no dirigido con `n` vértices puede tener entre:

```text
1 y n
```

componentes.

- una componente si es conexo;
- `n` componentes si todos los vértices están aislados.

---

### 3.7.6. Vértices aislados

Un vértice aislado tiene grado cero:

```text
grado(v) = 0
```

No está conectado mediante ninguna arista.

Ejemplo:

```text
A — B

C
```

Las componentes son:

```text
{A, B}
{C}
```

Por tanto, un vértice aislado constituye por sí mismo una componente conectada.

Esto es importante al implementar algoritmos: no deben ignorarse los vértices que no aparecen en ninguna arista.

---

### 3.7.7. Partición del conjunto de vértices

Las componentes conectadas forman una partición de `V`.

Esto significa que:

- cada vértice pertenece a una única componente;
- las componentes no se solapan;
- la unión de todas las componentes es `V`.

Formalmente:

```text
C₁ ∪ C₂ ∪ ... ∪ Cₖ = V
```

y para componentes diferentes:

```text
Cᵢ ∩ Cⱼ = ∅
```

Esta idea conecta directamente con Union-Find, que mantiene una colección de conjuntos disjuntos.

---

### 3.7.8. Relación de equivalencia

En un grafo no dirigido puede definirse la relación:

```text
u ~ v
```

si existe un camino entre `u` y `v`.

Esta relación es:

#### Reflexiva

Todo vértice está conectado consigo mismo mediante un camino de longitud cero.

```text
u ~ u
```

#### Simétrica

Si existe un camino de `u` a `v`, también puede recorrerse en sentido contrario.

```text
u ~ v  ⇒  v ~ u
```

#### Transitiva

Si `u` está conectado con `v` y `v` con `w`, entonces `u` está conectado con `w`.

```text
u ~ v y v ~ w  ⇒  u ~ w
```

Por tanto, la conectividad define clases de equivalencia. Cada clase es una componente conectada.

---

### 3.7.9. Componentes mediante BFS o DFS

Las componentes de un grafo estático pueden calcularse mediante BFS o DFS.

Procedimiento:

1. marcar todos los vértices como no visitados;
2. elegir un vértice no visitado;
3. ejecutar BFS o DFS desde él;
4. todos los vértices alcanzados forman una componente;
5. repetir desde otro vértice no visitado;
6. terminar cuando todos hayan sido visitados.

Pseudocódigo:

```text
COMPONENTES(grafo):

    visitados = conjunto vacío
    componentes = lista vacía

    para cada vértice v:

        si v no está visitado:

            componente = BFS_o_DFS(v)
            añadir componente
            marcar sus vértices como visitados

    devolver componentes
```

Complejidad:

```text
O(V + E)
```

porque cada vértice y cada arista se procesan un número constante de veces.

---

### 3.7.10. Ejemplo de componentes con DFS

Consideremos:

```text
A — B — C

D — E
|   |
F — G

H
```

#### Primera DFS desde A

Visita:

```text
A, B, C
```

Primera componente:

```text
{A, B, C}
```

#### Siguiente vértice no visitado: D

Visita:

```text
D, E, F, G
```

Segunda componente:

```text
{D, E, F, G}
```

#### Siguiente vértice no visitado: H

Visita:

```text
H
```

Tercera componente:

```text
{H}
```

Resultado:

```text
3 componentes
```

---

### 3.7.11. Componentes en grafos dirigidos

En grafos dirigidos la conectividad requiere una distinción adicional.

#### Componente débilmente conectada

Se ignora temporalmente la dirección de las aristas.

Si el subgrafo resultante es conexo, los vértices pertenecen a la misma componente débil.

Ejemplo:

```text
A → B ← C
```

Ignorando las flechas:

```text
A — B — C
```

Los tres vértices forman una componente débil.

#### Componente fuertemente conectada

Para cualquier par `u`, `v` deben existir caminos dirigidos:

```text
u → ... → v
v → ... → u
```

Ejemplo:

```text
A → B → C
↑       ↓
└───────┘
```

Los tres vértices forman una componente fuertemente conectada.

Union-Find clásico representa conectividad no dirigida. No calcula componentes fuertemente conectadas.

---

### 3.7.12. Cuándo usar BFS/DFS y cuándo Union-Find

| Situación | Método apropiado |
|---|---|
| Grafo estático completo | BFS o DFS |
| Calcular todas las componentes una vez | BFS o DFS |
| Añadir aristas progresivamente | Union-Find |
| Muchas consultas `¿u y v están conectados?` | Union-Find |
| Detectar ciclos al añadir aristas | Union-Find |
| Componentes fuertemente conectadas | Tarjan o Kosaraju |
| Eliminar aristas dinámicamente | Union-Find clásico no es suficiente |
| Recorrer los vértices de cada componente | BFS, DFS o agrupación posterior |

BFS y DFS exploran explícitamente el grafo.

Union-Find mantiene una representación compacta de la partición en componentes.

---

### 3.7.13. Estructura Union-Find

Union-Find mantiene varios conjuntos que no se solapan.

Estado inicial para:

```text
A, B, C, D, E
```

```text
{A} {B} {C} {D} {E}
```

Cada elemento comienza en su propio conjunto.

Al procesar conexiones:

```text
union(A, B)
union(C, D)
union(B, C)
```

las componentes evolucionan:

```text
{A, B} {C} {D} {E}
{A, B} {C, D} {E}
{A, B, C, D} {E}
```

Union-Find no necesita almacenar todos los caminos del grafo. Solo necesita saber qué elementos comparten representante.

---

### 3.7.14. Representación mediante árboles

Cada conjunto se representa internamente mediante un árbol.

Ejemplo:

```text
A
├── B
└── C
    └── D
```

El vértice raíz actúa como representante.

Puede almacenarse mediante un diccionario o vector:

```text
parent[A] = A
parent[B] = A
parent[C] = A
parent[D] = C
```

Un elemento es raíz cuando:

```text
parent[x] = x
```

Los árboles de Union-Find son estructuras internas. No son necesariamente subgrafos del grafo original.

---

### 3.7.15. Representante de una componente

Cada componente tiene un representante.

Ejemplo:

```text
Componente = {A, B, C, D}
Representante = A
```

El representante no tiene por qué poseer un significado especial en el problema.

Sirve como etiqueta interna para comparar componentes.

Dos vértices están conectados si:

```text
find(u) = find(v)
```

El representante puede cambiar después de una unión.

Por eso no debe asumirse que siempre será el menor vértice, salvo que la implementación lo garantice explícitamente.

---

### 3.7.16. Operación `find`

La operación:

```text
find(x)
```

recorre los enlaces `parent` hasta llegar a la raíz.

Pseudocódigo básico:

```text
FIND(x):

    mientras parent[x] != x:
        x = parent[x]

    devolver x
```

Ejemplo:

```text
parent[D] = C
parent[C] = A
parent[A] = A
```

Entonces:

```text
find(D) = A
```

porque el recorrido es:

```text
D → C → A
```

---

### 3.7.17. Operación `union`

La operación:

```text
union(x, y)
```

fusiona las componentes de `x` e `y`.

Proceso:

1. calcular `raíz_x = find(x)`;
2. calcular `raíz_y = find(y)`;
3. si son iguales, ya pertenecen al mismo conjunto;
4. si son diferentes, conectar una raíz bajo la otra.

Pseudocódigo básico:

```text
UNION(x, y):

    raíz_x = FIND(x)
    raíz_y = FIND(y)

    si raíz_x == raíz_y:
        devolver falso

    parent[raíz_y] = raíz_x
    devolver verdadero
```

El valor devuelto puede indicar si realmente se produjo una fusión.

---

### 3.7.18. Consulta de conectividad

Para saber si dos vértices pertenecen a la misma componente:

```text
conectados(u, v) =
    find(u) == find(v)
```

Ejemplo:

```text
find(A) = A
find(C) = A
find(E) = E
```

Entonces:

```text
A y C están conectados
A y E no están conectados
```

Esta consulta es la base de:

- detección de ciclos;
- Kruskal;
- fusión de componentes;
- validación de conectividad;
- consultas dinámicas.

---

### 3.7.19. Optimizaciones de Union-Find

Una implementación básica puede crear árboles muy altos.

Ejemplo desfavorable:

```text
A ← B ← C ← D ← E ← F
```

La consulta:

```text
find(F)
```

debe recorrer muchos enlaces.

Las dos optimizaciones clásicas son:

1. compresión de caminos;
2. unión por rango o tamaño.

Juntas hacen que las operaciones sean extremadamente eficientes.

---

### 3.7.20. Compresión de caminos

La compresión de caminos modifica `find`.

Después de localizar la raíz, todos los elementos visitados pasan a apuntar directamente a ella.

Antes:

```text
F → E → D → C → A
```

Después de:

```text
find(F)
```

puede quedar:

```text
F → A
E → A
D → A
C → A
```

Pseudocódigo recursivo:

```text
FIND(x):

    si parent[x] != x:
        parent[x] = FIND(parent[x])

    devolver parent[x]
```

La consulta no solo devuelve el representante: también acelera consultas futuras.

---

### 3.7.21. Unión por rango

El rango aproxima la altura del árbol.

Al fusionar dos componentes, la raíz de menor rango se coloca debajo de la de mayor rango.

```text
si rank[raíz_x] < rank[raíz_y]:
    parent[raíz_x] = raíz_y

si rank[raíz_x] > rank[raíz_y]:
    parent[raíz_y] = raíz_x

si son iguales:
    parent[raíz_y] = raíz_x
    rank[raíz_x] += 1
```

Esta técnica evita que los árboles crezcan innecesariamente.

El rango no siempre coincide con la altura real después de aplicar compresión de caminos.

---

### 3.7.22. Unión por tamaño

Una alternativa al rango consiste en almacenar:

```text
size[raíz] = número de elementos
```

Al unir:

```text
componente pequeña → debajo de componente grande
```

Pseudocódigo:

```text
si size[raíz_x] < size[raíz_y]:
    intercambiar raíces

parent[raíz_y] = raíz_x
size[raíz_x] += size[raíz_y]
```

Unión por rango y unión por tamaño cumplen un objetivo similar.

Normalmente se elige una de las dos, no ambas simultáneamente.

---

### 3.7.23. Complejidad de Union-Find

Con compresión de caminos y unión por rango o tamaño, una secuencia de operaciones tiene coste amortizado:

```text
O(α(V))
```

donde `α` es la función inversa de Ackermann.

Esta función crece tan lentamente que, para tamaños prácticos, su valor es muy pequeño.

Por ello suele describirse Union-Find como una estructura de coste:

```text
casi constante
```

Inicialización:

```text
O(V)
```

Memoria:

```text
O(V)
```

Cada elemento necesita al menos un padre y, normalmente, rango o tamaño.

---

### 3.7.24. Detección de ciclos con Union-Find

En un grafo no dirigido, una arista:

```text
u — v
```

forma un ciclo si `u` y `v` ya pertenecen a la misma componente antes de añadirla.

Criterio:

```text
si find(u) == find(v):
    la arista forma un ciclo
si no:
    union(u, v)
```

Pseudocódigo:

```text
para cada arista (u, v):

    si FIND(u) == FIND(v):
        ciclo detectado

    si no:
        UNION(u, v)
```

Union-Find detecta el momento en que una nueva arista conecta dos vértices que ya tenían algún camino entre sí.

---

### 3.7.25. Ejemplo de detección de ciclos

Procesamos:

```text
A—B
B—C
C—D
A—D
```

#### Arista `A—B`

```text
find(A) != find(B)
```

Se fusionan:

```text
{A, B}
```

#### Arista `B—C`

```text
find(B) != find(C)
```

Resultado:

```text
{A, B, C}
```

#### Arista `C—D`

Resultado:

```text
{A, B, C, D}
```

#### Arista `A—D`

Ahora:

```text
find(A) == find(D)
```

Ya existe un camino:

```text
A — B — C — D
```

La nueva arista cierra el ciclo:

```text
A — B — C — D — A
```

---

### 3.7.26. Relación con Kruskal

Kruskal procesa las aristas por peso ascendente.

Para cada arista:

```text
(u, v, peso)
```

consulta:

```text
find(u)
find(v)
```

#### Componentes diferentes

```text
find(u) != find(v)
```

La arista:

- no forma un ciclo;
- une dos componentes;
- puede seleccionarse;
- provoca `union(u, v)`.

#### Misma componente

```text
find(u) == find(v)
```

La arista formaría un ciclo y se rechaza.

Por tanto, Union-Find es la estructura que permite a Kruskal mantener eficientemente el bosque de componentes.

---

### 3.7.27. Componentes finales a partir de Union-Find

Después de procesar todas las aristas, puede obtenerse la componente de cada vértice mediante:

```text
find(v)
```

Ejemplo:

| Vértice | Representante |
|---|---|
| A | A |
| B | A |
| C | A |
| D | D |
| E | D |
| F | F |

Agrupando por representante:

```text
A → {A, B, C}
D → {D, E}
F → {F}
```

Para producir una salida estable puede utilizarse una etiqueta canónica, por ejemplo el menor vértice de cada componente.

La estructura interna puede tener otra raíz, pero la presentación puede utilizar una etiqueta legible.

---

### 3.7.28. Conectividad dinámica

Un problema de conectividad dinámica recibe operaciones a lo largo del tiempo.

Ejemplo:

```text
añadir A—B
consultar A y C
añadir B—C
consultar A y C
```

Union-Find responde:

```text
tras A—B:
A y C no están conectados

tras B—C:
A y C sí están conectados
```

Este modelo se denomina a veces conectividad dinámica incremental porque solo se añaden aristas.

Union-Find puede procesar grandes secuencias de:

```text
union
find
connected
```

de forma muy eficiente.

---

### 3.7.29. Limitación: eliminar aristas

Union-Find clásico maneja bien:

```text
añadir conexiones
fusionar componentes
```

pero no maneja directamente:

```text
eliminar una arista
dividir una componente
```

Supongamos:

```text
A — B — C
```

Después de fusionar los tres vértices, se elimina:

```text
B — C
```

La estructura Union-Find no conserva suficiente información para saber automáticamente que `C` debe separarse.

Para problemas con inserciones y eliminaciones pueden utilizarse:

- reconstrucción periódica;
- procesamiento offline;
- segment trees temporales con rollback;
- árboles dinámicos;
- algoritmos específicos de conectividad dinámica.

---

### 3.7.30. Procesamiento offline y rollback

Algunos problemas conocen todas las consultas por adelantado.

En ese caso pueden reorganizarse temporalmente y procesarse de forma offline.

Una variante denominada **Union-Find con rollback** permite deshacer uniones.

En lugar de aplicar compresión de caminos, guarda cambios en una pila:

```text
union
union
rollback
union
```

Esto resulta útil en:

- consultas temporales;
- divide y vencerás;
- segmentos de tiempo;
- conectividad con aristas activas durante intervalos.

Esta variante es más avanzada y no sustituye al Union-Find clásico en problemas sencillos.

---

### 3.7.31. Componentes en mapas y navegación

Un mapa de ocupación puede generar varias regiones libres separadas.

Ejemplo:

```text
████████████
█ S   █    █
█     █    █
███████    █
█        G █
████████████
```

Si una pared divide completamente el espacio, las celdas libres pueden pertenecer a componentes diferentes.

Antes de ejecutar A* o Dijkstra puede comprobarse:

```text
componente(inicio) == componente(objetivo)
```

Si son distintas:

- no existe camino;
- el planificador puede terminar inmediatamente;
- debe abrirse una conexión o cambiar el mapa.

En grids estáticos suele utilizarse BFS/DFS para etiquetar regiones. Union-Find es útil cuando las celdas o conexiones se habilitan progresivamente.

---

### 3.7.32. Aplicaciones en robótica

Union-Find y las componentes conectadas aparecen en varios problemas robóticos.

#### Mapas separados

Detectar regiones que todavía no están conectadas en un mapa topológico.

#### Fusión de grafos

Cuando dos subgrafos comparten una correspondencia fiable, pueden fusionarse sus componentes.

#### Redes multi-robot

Determinar qué robots pueden comunicarse entre sí.

```text
Robot A ↔ Robot B
Robot B ↔ Robot C
Robot D aislado
```

Componentes:

```text
{A, B, C}
{D}
```

#### Sensores y balizas

Comprobar qué sensores pertenecen a una misma red de comunicación.

#### Exploración

Agrupar regiones alcanzables y separar fronteras que pertenecen a espacios distintos.

#### Planificación

Evitar ejecutar un algoritmo de caminos mínimos entre regiones desconectadas.

#### Procesamiento de nubes de puntos

Agrupar elementos conectados según una relación de proximidad.

#### Segmentación

Fusionar regiones vecinas que cumplen un criterio común.

---

### 3.7.33. Unión de mapas y multi-robot SLAM

En multi-robot SLAM, cada robot puede construir inicialmente su propio grafo.

```text
Grafo del robot 1
Grafo del robot 2
Grafo del robot 3
```

Mientras no exista una observación común, los grafos pueden considerarse componentes independientes.

Cuando se detecta una correspondencia entre robots:

```text
landmark compartido
cierre de bucle inter-robot
pose relativa entre mapas
```

puede establecerse una conexión entre componentes.

Union-Find puede utilizarse para mantener una visión de alto nivel:

```text
¿Qué mapas ya están relacionados?
¿Qué robots pertenecen al mismo grupo de estimación?
¿Esta nueva correspondencia une dos mapas separados?
¿La observación crea una restricción redundante dentro de un grupo ya unido?
```

Sin embargo, Union-Find no calcula las transformaciones geométricas ni optimiza las poses.

Solo mantiene información de conectividad.

---

### 3.7.34. Union-Find no sustituye a la optimización de grafos

En Graph SLAM, una nueva arista puede representar una restricción geométrica:

```text
zᵢⱼ ≈ xᵢ⁻¹xⱼ
```

Union-Find puede indicar si las poses `i` y `j` ya pertenecen a la misma componente.

Pero no calcula:

- error residual;
- jacobianos;
- matrices de información;
- correcciones de pose;
- optimización no lineal;
- consistencia geométrica.

Por tanto:

```text
Union-Find
→ conectividad discreta

Optimización de grafos
→ estimación geométrica continua
```

Ambas herramientas pueden colaborar, pero resuelven problemas diferentes.

---

### 3.7.35. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `07_union_find_componentes.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/07_union_find_componentes.py)

El script está guardado en:

```text
Grafos/03_algoritmos/07_union_find_componentes.py
```

Este archivo crea un grafo no dirigido con varias componentes, implementa Union-Find con compresión de caminos y unión por rango, detecta ciclos, calcula las componentes mediante DFS y compara el resultado con NetworkX.

En este apartado solo se muestra el código del script que crea el grafo y calcula los resultados. No se hace referencia al código encargado de representar la animación.

#### Orden de las aristas

La función `obtener_aristas_union_find()` devuelve las aristas en el orden en que serán procesadas:

```python
def obtener_aristas_union_find():
    """
    Devuelve las aristas en el orden utilizado por la animación.

    El orden se ha elegido para mostrar:
    - varias fusiones entre componentes;
    - árboles internos de más de un nivel;
    - compresión de caminos;
    - aristas que se rechazan por formar ciclos.
    """

    return [
        # Primera componente: A, B, C, D, E, F.
        ("A", "B"),
        ("C", "D"),
        ("B", "C"),
        ("E", "F"),
        ("D", "E"),
        ("A", "C"),
        ("B", "E"),
        ("C", "F"),

        # Segunda componente: G, H, I, J.
        ("G", "H"),
        ("I", "J"),
        ("H", "I"),
        ("G", "J"),
        ("H", "J"),

        # Tercera componente: K, L, M.
        ("K", "L"),
        ("L", "M"),
        ("K", "M"),
    ]
```

El orden se ha elegido para que durante la ejecución aparezcan:

- fusiones entre componentes diferentes;
- árboles internos con varios niveles;
- compresión de caminos;
- aristas rechazadas porque formarían ciclos.

El vértice `N` no aparece en ninguna arista y permanece aislado.

#### Creación del grafo

```python
def crear_grafo_union_find():
    """
    Crea un grafo no dirigido con cuatro componentes conectadas.

    Componentes finales:
    - {A, B, C, D, E, F};
    - {G, H, I, J};
    - {K, L, M};
    - {N}, vértice aislado.
    """

    grafo = nx.Graph()

    grafo.add_nodes_from(list("ABCDEFGHIJKLMN"))
    grafo.add_edges_from(obtener_aristas_union_find())

    grafo.graph["edge_order"] = obtener_aristas_union_find()

    return grafo
```

El grafo contiene catorce vértices:

```text
A, B, C, D, E, F,
G, H, I, J,
K, L, M,
N
```

Las componentes finales previstas son:

```text
C1 = {A, B, C, D, E, F}
C2 = {G, H, I, J}
C3 = {K, L, M}
C4 = {N}
```

El orden de procesamiento se guarda en:

```python
grafo.graph["edge_order"]
```

De esta forma, la evolución es determinista.

#### Implementación de Union-Find

La clase `UnionFind` almacena los padres, rangos y tamaños de las componentes:

```python
class UnionFind:
    """
    Estructura de conjuntos disjuntos con:

    - compresión de caminos;
    - unión por rango;
    - tamaño almacenado en las raíces.
    """

    def __init__(self, elementos):
        self.parent = {
            elemento: elemento
            for elemento in elementos
        }
        self.rank = {
            elemento: 0
            for elemento in elementos
        }
        self.size = {
            elemento: 1
            for elemento in elementos
        }

    def raiz_sin_comprimir(self, elemento):
        """
        Obtiene la raíz sin modificar la estructura.
        """

        actual = elemento

        while self.parent[actual] != actual:
            actual = self.parent[actual]

        return actual

    def find(self, elemento):
        """
        Devuelve la raíz aplicando compresión de caminos.
        """

        if self.parent[elemento] != elemento:
            self.parent[elemento] = self.find(
                self.parent[elemento]
            )

        return self.parent[elemento]

    def find_con_traza(self, elemento):
        """
        Ejecuta find y devuelve:

        - raíz;
        - camino recorrido antes de comprimir;
        - cambios de padre producidos por la compresión.
        """

        camino = [elemento]
        actual = elemento

        while self.parent[actual] != actual:
            actual = self.parent[actual]
            camino.append(actual)

        raiz = actual
        cambios = []

        for nodo in camino[:-1]:
            padre_anterior = self.parent[nodo]

            if padre_anterior != raiz:
                self.parent[nodo] = raiz
                cambios.append(
                    (
                        nodo,
                        padre_anterior,
                        raiz,
                    )
                )

        return raiz, camino, cambios

    def union_raices(self, raiz_a, raiz_b):
        """
        Fusiona dos raíces mediante unión por rango.

        Devuelve información sobre la raíz que queda por encima.
        """

        if raiz_a == raiz_b:
            return {
                "merged": False,
                "new_root": raiz_a,
                "attached_root": None,
                "rank_increased": False,
            }

        if self.rank[raiz_a] < self.rank[raiz_b]:
            raiz_a, raiz_b = raiz_b, raiz_a

        self.parent[raiz_b] = raiz_a
        self.size[raiz_a] += self.size[raiz_b]

        rank_increased = False

        if self.rank[raiz_a] == self.rank[raiz_b]:
            self.rank[raiz_a] += 1
            rank_increased = True

        return {
            "merged": True,
            "new_root": raiz_a,
            "attached_root": raiz_b,
            "rank_increased": rank_increased,
        }

    def snapshot(self):
        """
        Devuelve una instantánea sin alterar los padres.
        """

        roots = {
            elemento: self.raiz_sin_comprimir(elemento)
            for elemento in self.parent
        }

        groups_by_root = {}

        for elemento, raiz in roots.items():
            groups_by_root.setdefault(raiz, []).append(elemento)

        components = []

        for raiz, elementos in groups_by_root.items():
            elementos_ordenados = sorted(elementos)
            components.append(
                (
                    elementos_ordenados[0],
                    elementos_ordenados,
                    raiz,
                )
            )

        components.sort(key=lambda item: item[0])

        component_map = {}

        for canonical_label, elementos, _ in components:
            for elemento in elementos:
                component_map[elemento] = canonical_label

        return {
            "parents": dict(self.parent),
            "ranks": dict(self.rank),
            "sizes": dict(self.size),
            "roots": roots,
            "components": [
                (canonical_label, elementos)
                for canonical_label, elementos, _ in components
            ],
            "component_map": component_map,
        }
```

La estructura utiliza:

```text
parent[x]
→ padre inmediato de x

rank[x]
→ aproximación de la altura del árbol cuya raíz es x

size[x]
→ número de elementos de la componente cuya raíz es x
```

La operación `find` aplica compresión de caminos. La función `find_con_traza` conserva además el camino recorrido y los cambios de padre para registrar cada paso.

La operación `union_raices` aplica unión por rango. Si ambos rangos son iguales, aumenta el rango de la nueva raíz.

El método `snapshot` crea una instantánea de:

- padres;
- rangos;
- tamaños;
- raíces;
- componentes;
- etiquetas canónicas.

La etiqueta canónica se toma del primer vértice de la componente ordenada, por lo que la presentación no depende de la raíz interna elegida.

#### Normalización de componentes

```python
def normalizar_componentes(componentes):
    """
    Convierte una colección de componentes en un conjunto comparable.
    """

    return {
        frozenset(componente)
        for componente in componentes
    }
```

La normalización permite comparar componentes independientemente del orden de sus vértices.

#### Cálculo independiente mediante DFS

```python
def calcular_componentes_dfs(grafo):
    """
    Calcula las componentes mediante una DFS iterativa determinista.
    """

    visitados = set()
    componentes = []

    for inicio in sorted(grafo.nodes()):
        if inicio in visitados:
            continue

        componente = []
        pila = [inicio]

        while pila:
            actual = pila.pop()

            if actual in visitados:
                continue

            visitados.add(actual)
            componente.append(actual)

            vecinos = sorted(
                grafo.neighbors(actual),
                reverse=True,
            )

            for vecino in vecinos:
                if vecino not in visitados:
                    pila.append(vecino)

        componentes.append(sorted(componente))

    return componentes
```

La DFS sirve como comprobación independiente. Su complejidad es:

```text
O(V + E)
```

#### Recuperación del orden de procesamiento

```python
def obtener_orden_aristas(grafo):
    """
    Recupera el orden explícito usado por Union-Find.
    """

    return list(
        grafo.graph.get(
            "edge_order",
            sorted(grafo.edges()),
        )
    )
```

Cuando el grafo contiene `edge_order`, se utiliza esa secuencia. En caso contrario, se emplea la lista ordenada de aristas.

#### Descripción de la compresión

```python
def describir_compresion(cambios):
    """
    Convierte los cambios de compresión en una explicación breve.
    """

    if not cambios:
        return "sin cambios de padre"

    return ", ".join(
        f"{nodo}: {padre_anterior}→{raiz}"
        for nodo, padre_anterior, raiz in cambios
    )
```

Ejemplo de salida:

```text
D: C→A, E: D→A
```

Si no cambia ningún padre:

```text
sin cambios de padre
```

#### Registro de estados

```python
def crear_estado_union_find(
    union_find,
    edge_order,
    edge_statuses,
    accepted_edges,
    rejected_edges,
    message,
    phase,
    active_edge=None,
    active_edge_index=None,
    action=None,
    find_path_u=None,
    find_path_v=None,
    root_u=None,
    root_v=None,
    compression_changes=None,
    union_info=None,
    dfs_components=None,
    networkx_components=None,
):
    """
    Crea una copia independiente del estado actual.
    """

    snapshot = union_find.snapshot()

    return {
        **snapshot,
        "edge_order": list(edge_order),
        "edge_statuses": dict(edge_statuses),
        "accepted_edges": list(accepted_edges),
        "rejected_edges": list(rejected_edges),
        "active_edge": active_edge,
        "active_edge_index": active_edge_index,
        "action": action,
        "find_path_u": list(find_path_u or []),
        "find_path_v": list(find_path_v or []),
        "root_u": root_u,
        "root_v": root_v,
        "compression_changes": list(
            compression_changes or []
        ),
        "union_info": dict(union_info or {}),
        "dfs_components": [
            list(component)
            for component in (dfs_components or [])
        ],
        "networkx_components": [
            list(component)
            for component in (networkx_components or [])
        ],
        "phase": phase,
        "message": message,
    }
```

Cada estado conserva:

| Campo | Información |
|---|---|
| `parents` | Padre inmediato de cada vértice |
| `ranks` | Rangos de las raíces |
| `sizes` | Tamaños almacenados en las raíces |
| `roots` | Representante de cada vértice |
| `components` | Componentes actuales |
| `component_map` | Etiqueta canónica de cada vértice |
| `accepted_edges` | Aristas que unieron componentes |
| `rejected_edges` | Aristas que formarían ciclos |
| `find_path_u` | Camino recorrido por `find(u)` |
| `find_path_v` | Camino recorrido por `find(v)` |
| `compression_changes` | Cambios de padre |
| `union_info` | Resultado de la unión |
| `phase` | Fase actual |
| `message` | Explicación del paso |

#### Ejecución paso a paso

```python
def ejecutar_union_find_por_pasos(grafo):
    """
    Procesa todas las aristas con Union-Find.

    Para cada arista se registran dos estados principales:

    1. ejecución de find sobre ambos extremos;
    2. unión de componentes o rechazo por ciclo.

    Al final se comprimen todos los caminos y se comparan las componentes
    con una DFS manual y con NetworkX.
    """

    edge_order = obtener_orden_aristas(grafo)
    union_find = UnionFind(sorted(grafo.nodes()))

    edge_statuses = {}
    accepted_edges = []
    rejected_edges = []
    states = []

    states.append(
        crear_estado_union_find(
            union_find=union_find,
            edge_order=edge_order,
            edge_statuses=edge_statuses,
            accepted_edges=accepted_edges,
            rejected_edges=rejected_edges,
            message=(
                "Inicialización: cada vértice forma su propia componente. "
                "El vértice N permanecerá aislado."
            ),
            phase="initial",
        )
    )

    for edge_index, (origin, destination) in enumerate(edge_order):
        root_origin, path_origin, changes_origin = (
            union_find.find_con_traza(origin)
        )
        root_destination, path_destination, changes_destination = (
            union_find.find_con_traza(destination)
        )

        all_changes = changes_origin + changes_destination

        states.append(
            crear_estado_union_find(
                union_find=union_find,
                edge_order=edge_order,
                edge_statuses=edge_statuses,
                accepted_edges=accepted_edges,
                rejected_edges=rejected_edges,
                active_edge=(origin, destination),
                active_edge_index=edge_index,
                action="inspect",
                find_path_u=path_origin,
                find_path_v=path_destination,
                root_u=root_origin,
                root_v=root_destination,
                compression_changes=all_changes,
                message=(
                    f"Se examina {origin}—{destination}. "
                    f"Compresión: {describir_compresion(all_changes)}."
                ),
                phase="processing",
            )
        )

        if root_origin != root_destination:
            union_info = union_find.union_raices(
                root_origin,
                root_destination,
            )

            accepted_edges.append((origin, destination))
            edge_statuses[edge_index] = "accepted"

            new_root = union_info["new_root"]
            attached_root = union_info["attached_root"]

            rank_message = (
                " El rango de la nueva raíz aumenta."
                if union_info["rank_increased"]
                else ""
            )

            states.append(
                crear_estado_union_find(
                    union_find=union_find,
                    edge_order=edge_order,
                    edge_statuses=edge_statuses,
                    accepted_edges=accepted_edges,
                    rejected_edges=rejected_edges,
                    active_edge=(origin, destination),
                    active_edge_index=edge_index,
                    action="accepted",
                    find_path_u=path_origin,
                    find_path_v=path_destination,
                    root_u=root_origin,
                    root_v=root_destination,
                    compression_changes=all_changes,
                    union_info=union_info,
                    message=(
                        f"Raíces diferentes: {root_origin} y "
                        f"{root_destination}. Se acepta la arista y "
                        f"{attached_root} pasa a depender de {new_root}."
                        f"{rank_message}"
                    ),
                    phase="processing",
                )
            )
        else:
            rejected_edges.append((origin, destination))
            edge_statuses[edge_index] = "rejected"

            states.append(
                crear_estado_union_find(
                    union_find=union_find,
                    edge_order=edge_order,
                    edge_statuses=edge_statuses,
                    accepted_edges=accepted_edges,
                    rejected_edges=rejected_edges,
                    active_edge=(origin, destination),
                    active_edge_index=edge_index,
                    action="rejected",
                    find_path_u=path_origin,
                    find_path_v=path_destination,
                    root_u=root_origin,
                    root_v=root_destination,
                    compression_changes=all_changes,
                    message=(
                        f"Ambos extremos tienen la raíz {root_origin}. "
                        "La arista se rechaza porque cerraría un ciclo."
                    ),
                    phase="processing",
                )
            )

    # Compresión final de todos los caminos.
    final_compression_changes = []

    for node in sorted(grafo.nodes()):
        _, _, changes = union_find.find_con_traza(node)
        final_compression_changes.extend(changes)

    states.append(
        crear_estado_union_find(
            union_find=union_find,
            edge_order=edge_order,
            edge_statuses=edge_statuses,
            accepted_edges=accepted_edges,
            rejected_edges=rejected_edges,
            compression_changes=final_compression_changes,
            message=(
                "Compresión final: todos los vértices apuntan "
                "directamente al representante de su componente."
            ),
            phase="compression",
        )
    )

    dfs_components = calcular_componentes_dfs(grafo)
    networkx_components = [
        sorted(component)
        for component in nx.connected_components(grafo)
    ]
    networkx_components.sort(key=lambda component: component[0])

    final_snapshot = union_find.snapshot()
    union_find_components = [
        component
        for _, component in final_snapshot["components"]
    ]

    states.append(
        crear_estado_union_find(
            union_find=union_find,
            edge_order=edge_order,
            edge_statuses=edge_statuses,
            accepted_edges=accepted_edges,
            rejected_edges=rejected_edges,
            dfs_components=dfs_components,
            networkx_components=networkx_components,
            message=(
                "Resultado final: Union-Find, DFS y NetworkX coinciden "
                "en cuatro componentes. Las seis aristas rechazadas "
                "corresponden a conexiones que formarían ciclos."
            ),
            phase="finished",
        )
    )

    return {
        "states": states,
        "parents": dict(union_find.parent),
        "ranks": dict(union_find.rank),
        "sizes": dict(union_find.size),
        "components": union_find_components,
        "dfs_components": dfs_components,
        "networkx_components": networkx_components,
        "accepted_edges": accepted_edges,
        "rejected_edges": rejected_edges,
        "edge_statuses": edge_statuses,
    }
```

Para cada arista:

```text
u — v
```

se calculan sus representantes.

Cuando:

```python
root_origin != root_destination
```

la arista une componentes distintas, se acepta y se ejecuta `union`.

Cuando:

```python
root_origin == root_destination
```

ya existe un camino entre los extremos y la arista se rechaza porque cerraría un ciclo.

Al finalizar se comprimen todos los caminos y se comparan las componentes obtenidas mediante:

```text
Union-Find
DFS manual
NetworkX
```

#### Comprobación con NetworkX

```python
def comprobar_con_networkx(grafo, resultado):
    """
    Compara Union-Find con DFS y NetworkX.

    También verifica la identidad del rango cíclico:

        E - V + C

    que coincide con el número de aristas rechazadas al construir un
    bosque de expansión.
    """

    components_union_find = normalizar_componentes(
        resultado["components"]
    )
    components_dfs = normalizar_componentes(
        resultado["dfs_components"]
    )
    components_networkx = normalizar_componentes(
        resultado["networkx_components"]
    )

    number_of_components = nx.number_connected_components(grafo)

    expected_forest_edges = (
        grafo.number_of_nodes()
        - number_of_components
    )

    cyclomatic_number = (
        grafo.number_of_edges()
        - grafo.number_of_nodes()
        + number_of_components
    )

    forest = nx.Graph()
    forest.add_nodes_from(grafo.nodes())
    forest.add_edges_from(resultado["accepted_edges"])

    rejected_edges_are_cycles = all(
        nx.has_path(forest, origin, destination)
        for origin, destination in resultado["rejected_edges"]
    )

    return {
        "union_find_matches_dfs": (
            components_union_find == components_dfs
        ),
        "union_find_matches_networkx": (
            components_union_find == components_networkx
        ),
        "accepted_edge_count_matches": (
            len(resultado["accepted_edges"])
            == expected_forest_edges
        ),
        "rejected_edge_count_matches": (
            len(resultado["rejected_edges"])
            == cyclomatic_number
        ),
        "rejected_edges_are_cycles": rejected_edges_are_cycles,
        "forest_is_acyclic": nx.is_forest(forest),
        "forest_component_count_matches": (
            nx.number_connected_components(forest)
            == number_of_components
        ),
    }
```

La función comprueba:

- que Union-Find coincide con DFS;
- que Union-Find coincide con NetworkX;
- que las aristas aceptadas forman un bosque;
- que el bosque conserva el mismo número de componentes;
- que toda arista rechazada une vértices ya conectados;
- que el número de aristas aceptadas es `V - C`;
- que el número de aristas rechazadas coincide con `E - V + C`.

En este ejemplo:

```text
V = 14
E = 16
C = 4
```

Por tanto:

```text
aristas aceptadas = V - C = 14 - 4 = 10
aristas rechazadas = E - V + C = 16 - 14 + 4 = 6
```

#### Resultado final

| Componente | Vértices | Tamaño |
|---|---|---:|
| C1 | A, B, C, D, E, F | 6 |
| C2 | G, H, I, J | 4 |
| C3 | K, L, M | 3 |
| C4 | N | 1 |

Aristas aceptadas:

```text
A—B
C—D
B—C
E—F
D—E
G—H
I—J
H—I
K—L
L—M
```

Aristas rechazadas porque formarían ciclos:

```text
A—C
B—E
C—F
G—J
H—J
K—M
```

> **Idea clave:**  
> Union-Find compara los representantes de los extremos. Si son distintos, fusiona las componentes; si son iguales, la arista es redundante para la conectividad y cerraría un ciclo.

---

### 3.7.36. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `07_union_find_componentes.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/07_union_find_componentes.png)

![Estado final de Union-Find y las componentes conectadas](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/07_union_find_componentes.png)

La imagen muestra las cuatro componentes finales:

```text
{A, B, C, D, E, F}
{G, H, I, J}
{K, L, M}
{N}
```

Los vértices de una misma componente comparten color. `N` aparece aislado y forma una componente de tamaño uno.

Las aristas verdes son las diez conexiones aceptadas por Union-Find. Juntas forman un bosque sin ciclos.

Las aristas naranjas discontinuas son las seis conexiones rechazadas porque sus extremos ya estaban conectados.

En las tarjetas de la izquierda aparecen:

```text
p     = padre inmediato
raíz  = representante
rango = rango almacenado en la raíz
tam   = tamaño almacenado en la raíz
```

Después de la compresión final, los vértices no raíz apuntan directamente a su representante.

El panel inferior resume cada arista:

```text
✓ unión
→ fusionó dos componentes

× ciclo
→ fue rechazada
```

> **Interpretación:**  
> La imagen diferencia el grafo original del bosque construido por Union-Find. Las aristas rechazadas siguen perteneciendo al grafo, pero no son necesarias para conservar sus componentes conectadas.

---

### 3.7.37. Vídeo o demostración visual

[07_union_find_componentes.webm](https://github.com/user-attachments/assets/3fb518a1-9b90-4bd9-924d-e9f9902e81db)

El vídeo muestra la ejecución completa desde los catorce conjuntos independientes hasta las cuatro componentes finales.

Durante la animación se observa:

1. la creación de una componente por vértice;
2. la permanencia de `N` como vértice aislado;
3. la selección de cada arista;
4. la ejecución de `find` sobre ambos extremos;
5. los caminos recorridos hasta las raíces;
6. la compresión de caminos;
7. la comparación de representantes;
8. la aceptación de una arista entre componentes diferentes;
9. la unión por rango;
10. la actualización del tamaño;
11. la reducción del número de componentes;
12. el cambio de color de las componentes fusionadas;
13. el rechazo de las aristas que cerrarían ciclos;
14. la compresión final;
15. la comparación con DFS y NetworkX.

En la parte superior aparece una operación del tipo:

```text
find(u): u → ... → raíz_u
find(v): v → ... → raíz_v
```

Cuando las raíces son diferentes:

```text
raíz_u != raíz_v
→ se acepta la arista
→ se ejecuta union
```

Cuando las raíces coinciden:

```text
raíz_u == raíz_v
→ los extremos ya estaban conectados
→ la arista formaría un ciclo
```

El panel inferior utiliza:

```text
Amarillo → arista pendiente
Rojo     → arista examinada
Verde    → unión aceptada
Naranja  → rechazada por ciclo
```

La animación finaliza con:

```text
4 componentes
10 aristas aceptadas
6 aristas rechazadas
```

También permite distinguir:

```text
padre inmediato
→ enlace interno almacenado en parent

raíz
→ representante de la componente

etiqueta canónica
→ nombre estable utilizado para mostrar la componente
```

> **Idea visual principal:**  
> Cada unión reduce en uno el número de componentes. Las aristas rechazadas no cambian la conectividad porque sus extremos ya pertenecían al mismo conjunto.

---

### 3.7.38. Comparación entre BFS, DFS y Union-Find

| Característica | BFS | DFS | Union-Find |
|---|---|---|---|
| Recorre el grafo | Sí | Sí | No de forma explícita |
| Calcula componentes estáticas | Sí | Sí | Sí al procesar aristas |
| Consulta de conectividad repetida | Requiere búsqueda o etiquetas | Requiere búsqueda o etiquetas | Muy eficiente |
| Añadir aristas | Puede requerir nuevo recorrido | Puede requerir nuevo recorrido | Unión eficiente |
| Eliminar aristas | Recalcular puede ser necesario | Recalcular puede ser necesario | No soportado directamente |
| Devuelve orden de exploración | Sí | Sí | No |
| Detecta ciclos no dirigidos | Sí | Sí | Sí al añadir aristas |
| Componentes fuertes dirigidas | No directamente | Con algoritmos específicos | No |
| Memoria principal | Cola y visitados | Pila y visitados | Padres y rangos/tamaños |

Union-Find no reemplaza BFS o DFS en todos los contextos.

Cada herramienta conserva información diferente.

---

### 3.7.39. Errores comunes

| Error | Consecuencia |
|---|---|
| Ignorar vértices aislados | Se pierde una componente |
| Confundir conjunto conectado con componente máxima | Se devuelven subconjuntos incompletos |
| Usar Union-Find para componentes fuertes | El resultado es incorrecto |
| Comparar `parent[u]` y `parent[v]` sin ejecutar `find` | Pueden parecer distintos aunque compartan raíz |
| Aplicar `union` sin obtener las raíces | Se crean estructuras incorrectas |
| Unir siempre en una dirección | Pueden aparecer árboles altos |
| No aplicar rango o tamaño | Empeora el rendimiento |
| Interpretar el rango como tamaño exacto | Se usa incorrectamente la estructura |
| Suponer que el representante es estable | Puede cambiar después de una unión |
| Suponer que la raíz es el menor elemento | No está garantizado |
| Aplicar compresión de caminos incorrectamente | Se rompen enlaces internos |
| Añadir una arista antes de comprobar sus raíces | Puede ocultarse la detección del ciclo |
| Usar Union-Find para eliminar aristas | La estructura no puede separar componentes |
| Confundir árbol interno con aristas del grafo | `parent` no representa necesariamente conexiones reales |
| No normalizar resultados para mostrarlos | Las etiquetas pueden cambiar entre ejecuciones |
| Ejecutar caminos mínimos entre componentes distintas | Se realiza trabajo innecesario |
| Confundir conectividad con consistencia geométrica | Un grafo conectado puede contener restricciones erróneas |

---

### 3.7.40. Correctitud intuitiva

Union-Find mantiene el siguiente invariante:

```text
dos elementos tienen la misma raíz
si y solo si pertenecen al mismo conjunto
```

Inicialmente, cada elemento es su propia raíz.

```text
find(x) = x
```

Cuando se ejecuta:

```text
union(x, y)
```

se fusionan exactamente las dos componentes que contienen a `x` e `y`.

La compresión de caminos cambia la forma interna, pero no cambia qué elementos pertenecen a cada conjunto.

La unión por rango o tamaño también modifica la estructura interna sin alterar la partición.

Por tanto, las consultas de conectividad permanecen correctas.

---

### 3.7.41. Variantes y extensiones

Union-Find puede ampliarse para almacenar información adicional por componente.

Ejemplos:

- tamaño;
- peso total;
- mínimo o máximo;
- número de aristas;
- etiqueta semántica;
- estado activo;
- suma de valores;
- paridad;
- diferencias relativas.

Algunas variantes permiten mantener relaciones adicionales entre un nodo y su raíz.

Sin embargo, cada ampliación debe preservar correctamente las actualizaciones durante `find` y `union`.

---

### 3.7.42. Resumen del apartado

Ideas principales:

- Una componente conectada es un conjunto máximo de vértices mutuamente alcanzables.
- Un grafo conexo tiene una sola componente.
- Un vértice aislado forma una componente de tamaño uno.
- Las componentes forman una partición del conjunto de vértices.
- BFS y DFS calculan componentes estáticas en `O(V + E)`.
- En grafos dirigidos existen componentes débiles y fuertes.
- Union-Find mantiene conjuntos disjuntos.
- Cada conjunto se representa mediante un árbol interno.
- `find` devuelve el representante.
- `union` fusiona dos componentes.
- Dos vértices están conectados si tienen la misma raíz.
- La compresión de caminos aplana los árboles.
- La unión por rango o tamaño evita árboles profundos.
- El coste amortizado es `O(α(V))`.
- Una arista forma un ciclo si sus extremos ya comparten representante.
- Kruskal utiliza Union-Find para evitar ciclos.
- Union-Find funciona especialmente bien al añadir aristas.
- Union-Find clásico no permite eliminar conexiones de forma directa.
- En mapas puede detectar regiones separadas.
- En multi-robot SLAM puede indicar qué grafos ya están relacionados.
- Union-Find no sustituye a la optimización geométrica.

---

### 3.7.43. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas, vecinos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Distingue grafos dirigidos y no dirigidos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Introduce conectividad, componentes y ciclos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Union-Find utiliza vectores o diccionarios de padres |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | BFS puede identificar una componente completa |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | DFS puede recorrer todas las componentes |
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#36-árboles-de-expansión-mínima-prim-y-kruskal) | Kruskal utiliza Union-Find |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Permite contrastar conectividad no dirigida con estructura dirigida |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Las componentes indican regiones alcanzables |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Evita planificar entre estados desconectados |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#61-introducción-a-slam) | Un mapa puede contener regiones todavía no relacionadas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Union-Find puede mantener conectividad entre subgrafos |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#68-slam-multi-robot) | Las correspondencias pueden fusionar componentes de mapas |

---

### 3.7.44. Siguiente lectura recomendada

Después de estudiar Union-Find y componentes conectadas, las siguientes lecturas recomendadas son:

1. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar dependencias dirigidas sin ciclos.

2. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos)  
   Para profundizar en cortes y capacidad de conexión.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación)  
   Para aplicar componentes a regiones alcanzables.

4. [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#68-slam-multi-robot)  
   Para analizar la fusión de submapas y grafos de distintos robots.

> **Idea de continuidad:**  
> Union-Find organiza conectividad no dirigida mediante conjuntos disjuntos. El siguiente apartado estudiará grafos dirigidos acíclicos, donde la ausencia de ciclos permite ordenar dependencias.

---

---

<a id="3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico"></a>

## 3.8. Grafos dirigidos acíclicos y ordenamiento topológico

Un **grafo dirigido acíclico**, abreviado como **DAG** por *Directed Acyclic Graph*, es un grafo dirigido que no contiene ningún ciclo dirigido.

Los DAG son especialmente útiles para representar dependencias:

```text
una tarea debe terminar antes de que otra pueda comenzar
```

Ejemplos:

- pasos de un proceso industrial;
- compilación de módulos de software;
- prerrequisitos de asignaturas;
- ejecución de tareas de un robot;
- dependencias entre nodos de procesamiento;
- planificación de acciones;
- flujos de trabajo;
- etapas de una misión;
- automatización de procesos.

Cuando las dependencias forman un DAG, es posible obtener un **orden topológico**: una secuencia lineal de vértices que respeta todas las precedencias.

Si existe una arista:

```text
u → v
```

entonces `u` debe aparecer antes que `v` en cualquier orden topológico válido.

> **Idea principal:**  
> Un DAG representa tareas o estados con dependencias que avanzan en una dirección y nunca regresan mediante un ciclo. El ordenamiento topológico transforma esas dependencias parciales en una secuencia de ejecución válida.

---

### 3.8.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC38["3.8. DAG y ordenamiento topológico"]

    SEC3 --> SEC38

    SEC38 --> DAG["Grafos dirigidos acíclicos"]
    SEC38 --> DEP["Dependencias"]
    SEC38 --> TOP["Orden topológico"]
    SEC38 --> KAHN["Algoritmo de Kahn"]
    SEC38 --> DFS["Orden topológico con DFS"]
    SEC38 --> CYCLE["Detección de ciclos"]
    SEC38 --> PAR["Paralelismo y niveles"]
    SEC38 --> ROB["Aplicaciones en robótica"]
    SEC38 --> CODE["Código, imagen y vídeo"]

    DAG --> SOURCE["Fuentes y sumideros"]
    TOP --> MULTI["Órdenes múltiples"]
    KAHN --> INDEG["Grados de entrada"]
    DFS --> POST["Postorden inverso"]
    CYCLE --> INVALID["Dependencias imposibles"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC38 section;
    class DAG,DEP,TOP,KAHN,DFS,CYCLE,PAR,ROB,CODE,SOURCE,MULTI,INDEG,POST,INVALID item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC38 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico" "Ir a 3.8. DAG y ordenamiento topológico"
    click DAG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#384-qué-es-un-dag" "Ir a 3.8.4. Qué es un DAG"
    click DEP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#389-dependencias-y-precedencias" "Ir a 3.8.9. Dependencias"
    click TOP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3812-qué-es-un-orden-topológico" "Ir a 3.8.12. Orden topológico"
    click KAHN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3818-algoritmo-de-kahn" "Ir a 3.8.18. Algoritmo de Kahn"
    click DFS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3824-ordenamiento-topológico-mediante-dfs" "Ir a 3.8.24. Orden topológico mediante DFS"
    click CYCLE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3829-detección-de-ciclos-dirigidos" "Ir a 3.8.29. Detección de ciclos"
    click PAR "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3832-niveles-y-ejecución-paralela" "Ir a 3.8.32. Paralelismo"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3834-aplicaciones-en-robótica" "Ir a 3.8.34. Aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3835-código-del-apartado" "Ir a 3.8.35. Código del apartado"
```

---

### 3.8.2. Objetivo del apartado

El objetivo de este apartado es comprender cómo representar dependencias mediante DAG y cómo obtener una secuencia de ejecución válida.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué diferencia existe entre un grafo dirigido general y un DAG?
- ¿Qué es un ciclo dirigido?
- ¿Por qué un DAG siempre tiene al menos una fuente y un sumidero?
- ¿Qué representan el grado de entrada y el grado de salida?
- ¿Qué significa que una tarea dependa de otra?
- ¿Qué es una relación de precedencia?
- ¿Qué es un orden topológico?
- ¿Puede un DAG tener varios órdenes topológicos?
- ¿Cuándo es único el orden?
- ¿Por qué un grafo con ciclos no admite orden topológico?
- ¿Cómo funciona el algoritmo de Kahn?
- ¿Cómo se actualizan los grados de entrada?
- ¿Cómo detecta Kahn un ciclo?
- ¿Cómo obtiene DFS un orden topológico?
- ¿Qué representa el postorden inverso?
- ¿Cómo detecta DFS una arista de retorno?
- ¿Qué complejidad tienen ambos algoritmos?
- ¿Cómo se identifican tareas que pueden ejecutarse en paralelo?
- ¿Cómo se calculan niveles de dependencia?
- ¿Cómo se aplican los DAG a tareas de un robot?
- ¿Qué relación tienen con ROS 2, automatización y robots industriales?
- ¿Qué diferencia existe entre un DAG de tareas y un grafo de poses de SLAM?

---

### 3.8.3. Motivación: ordenar tareas con dependencias

Supongamos que un robot debe realizar las siguientes tareas:

```text
encender sistemas
comprobar batería
inicializar sensores
cargar mapa
localizarse
planificar una ruta
activar la navegación
recoger un objeto
transportarlo
depositarlo
```

Estas tareas no pueden ejecutarse en cualquier orden.

Por ejemplo:

```text
inicializar sensores
        ↓
localizarse
        ↓
planificar ruta
        ↓
activar navegación
```

También puede ser necesario cargar el mapa antes de planificar:

```text
cargar mapa
      ↓
planificar ruta
```

Las dependencias no determinan siempre una única secuencia. Algunas tareas independientes pueden intercambiarse o ejecutarse en paralelo.

El DAG describe qué debe ocurrir antes, sin imponer restricciones innecesarias entre tareas independientes.

---

### 3.8.4. Qué es un DAG

Un DAG es un grafo:

```text
G = (V, E)
```

que cumple dos condiciones.

#### Es dirigido

Cada arista tiene una orientación:

```text
u → v
```

#### Es acíclico

No existe ningún camino dirigido no vacío que comience y termine en el mismo vértice.

No puede existir:

```text
v₀ → v₁ → v₂ → ... → v₀
```

Ejemplo de DAG:

```text
A → B → D
 \      ↑
  → C ──┘
```

Ejemplo que no es DAG:

```text
A → B → C
↑       ↓
└───────┘
```

El segundo grafo contiene el ciclo:

```text
A → B → C → A
```

---

### 3.8.5. Ciclo dirigido

Un ciclo dirigido es una secuencia:

```text
v₀ → v₁ → ... → vₖ
```

tal que:

```text
vₖ = v₀
```

y todas las aristas se recorren respetando su dirección.

Es importante distinguir un ciclo dirigido de un ciclo que aparece al ignorar las flechas.

Ejemplo:

```text
A → B
A → C
C → B
```

Si se ignoran las direcciones, aparece el triángulo:

```text
A — B — C — A
```

Pero el grafo dirigido no contiene un ciclo, porque no puede regresarse a `A` siguiendo las flechas.

Por tanto, sí es un DAG.

---

### 3.8.6. Fuentes y sumideros

Una **fuente** es un vértice con grado de entrada cero:

```text
grado_entrada(v) = 0
```

No depende de ningún predecesor.

Un **sumidero** es un vértice con grado de salida cero:

```text
grado_salida(v) = 0
```

No precede a ninguna otra tarea.

Ejemplo:

```text
A → C → E
B → D → E
```

Fuentes:

```text
A, B
```

Sumidero:

```text
E
```

En un DAG finito no vacío siempre existe al menos una fuente y al menos un sumidero.

---

### 3.8.7. Por qué todo DAG tiene una fuente

Supongamos que un DAG finito no tuviera ninguna fuente.

Entonces cada vértice tendría al menos una arista entrante.

Partiendo de cualquier vértice, podría seguirse repetidamente un predecesor:

```text
v₀ ← v₁ ← v₂ ← v₃ ← ...
```

Como el grafo tiene un número finito de vértices, en algún momento se repetiría uno.

La repetición produciría un ciclo dirigido.

Esto contradice que el grafo sea acíclico.

Por tanto, todo DAG finito contiene al menos una fuente.

El mismo razonamiento, siguiendo sucesores, demuestra que contiene al menos un sumidero.

---

### 3.8.8. Interpretación temporal

Una arista:

```text
u → v
```

puede interpretarse como:

```text
u debe completarse antes que v
```

No significa necesariamente que `v` comience inmediatamente después de `u`.

Tampoco significa que `u` sea el único requisito de `v`.

Ejemplo:

```text
A → D
B → D
C → D
```

La tarea `D` necesita que se completen:

```text
A, B y C
```

La dependencia es de precedencia, no de proximidad temporal.

---

### 3.8.9. Dependencias y precedencias

Una dependencia puede representar:

- un requisito lógico;
- disponibilidad de datos;
- finalización de una tarea;
- liberación de un recurso;
- validación de seguridad;
- preparación de una herramienta;
- confirmación de un sensor;
- resultado de otro algoritmo.

Ejemplo industrial:

```text
detectar pieza
      ↓
estimar pose
      ↓
planificar agarre
      ↓
cerrar pinza
      ↓
mover pieza
```

Si una tarea depende indirectamente de otra, no es obligatorio almacenar una arista directa.

Por ejemplo:

```text
A → B → C
```

ya implica que `A` precede a `C`.

---

### 3.8.10. Predecesores y sucesores

Para un vértice `v`:

#### Predecesores directos

Son los vértices con aristas:

```text
u → v
```

#### Sucesores directos

Son los vértices con aristas:

```text
v → w
```

Ejemplo:

```text
A → D
B → D
D → E
D → F
```

Para `D`:

```text
predecesores = {A, B}
sucesores = {E, F}
```

Los predecesores deben aparecer antes que `D`.

Los sucesores deben aparecer después.

---

### 3.8.11. Orden parcial

Las dependencias de un DAG definen un **orden parcial**.

No todos los pares de tareas tienen que ser comparables.

Ejemplo:

```text
A → C
B → C
```

Se sabe que:

```text
A antes que C
B antes que C
```

Pero no se impone ninguna relación entre:

```text
A y B
```

Pueden ejecutarse en cualquier orden o en paralelo.

El orden topológico transforma este orden parcial en un orden lineal compatible.

---

### 3.8.12. Qué es un orden topológico

Un orden topológico es una secuencia de todos los vértices:

```text
v₁, v₂, ..., vₙ
```

tal que para cada arista:

```text
u → v
```

la posición de `u` es anterior a la posición de `v`.

Formalmente:

```text
posición(u) < posición(v)
```

Ejemplo:

```text
A → C
B → C
C → D
```

Órdenes válidos:

```text
A, B, C, D
B, A, C, D
```

Orden inválido:

```text
C, A, B, D
```

porque `C` aparece antes que sus requisitos `A` y `B`.

---

### 3.8.13. Un DAG puede tener varios órdenes

Cuando existen tareas independientes, pueden aparecer varios órdenes topológicos.

Ejemplo:

```text
A → C
B → C
```

Órdenes válidos:

```text
A, B, C
B, A, C
```

Ambos respetan las dependencias.

El algoritmo puede devolver cualquiera de ellos.

Para obtener resultados reproducibles puede aplicarse un criterio de desempate:

```text
menor identificador
orden alfabético
prioridad de tarea
fecha límite
orden de inserción
```

El desempate no cambia la validez, pero sí la secuencia concreta.

---

### 3.8.14. Cuándo es único el orden topológico

Un DAG tiene orden topológico único cuando en cada paso solo existe una elección válida.

En el algoritmo de Kahn esto significa:

```text
la colección de vértices con grado de entrada cero
contiene exactamente un vértice en cada iteración
```

Ejemplo único:

```text
A → B → C → D
```

Solo puede ordenarse como:

```text
A, B, C, D
```

Ejemplo no único:

```text
A → C
B → C
```

Al inicio hay dos fuentes:

```text
A y B
```

Por tanto, existen al menos dos órdenes válidos.

---

### 3.8.15. Existencia del orden topológico

Un grafo dirigido tiene un orden topológico si y solo si es acíclico.

```text
DAG
⇔
existe un orden topológico
```

#### Si existe un orden topológico

No puede haber un ciclo, porque en un ciclo cada vértice tendría que aparecer antes que el siguiente y, al mismo tiempo, el último antes que el primero.

#### Si el grafo es acíclico

Existe al menos una fuente.

Se elimina esa fuente, el subgrafo restante sigue siendo acíclico y puede repetirse el proceso.

Este razonamiento constituye la base del algoritmo de Kahn.

---

### 3.8.16. Ejemplo de tareas de un robot

Consideremos estas tareas:

| Vértice | Tarea |
|---|---|
| A | Encender sistemas |
| B | Comprobar batería |
| C | Inicializar sensores |
| D | Cargar mapa |
| E | Localizar robot |
| F | Planificar ruta |
| G | Activar navegación |
| H | Recoger objeto |
| I | Transportar objeto |
| J | Depositar objeto |

Dependencias:

```text
A → B
A → C
A → D
B → G
C → E
D → E
D → F
E → F
F → G
G → H
H → I
I → J
```

Una secuencia válida es:

```text
A, B, C, D, E, F, G, H, I, J
```

Otra posible secuencia es:

```text
A, D, C, E, F, B, G, H, I, J
```

La segunda también es válida porque `B` solo necesita completarse antes de `G`.

---

### 3.8.17. Validación manual de un orden

Para validar una secuencia puede construirse:

```text
posición[vértice]
```

Ejemplo:

```text
orden = [A, C, B, D]
```

Entonces:

```text
posición[A] = 0
posición[C] = 1
posición[B] = 2
posición[D] = 3
```

Para cada arista `u → v` se comprueba:

```text
posición[u] < posición[v]
```

Si alguna arista incumple esta condición, el orden no es válido.

Complejidad:

```text
O(V + E)
```

---

### 3.8.18. Algoritmo de Kahn

El algoritmo de Kahn construye el orden eliminando repetidamente fuentes.

Pasos:

1. calcular el grado de entrada de cada vértice;
2. insertar todas las fuentes en una cola;
3. extraer una fuente;
4. añadirla al orden;
5. eliminar conceptualmente sus aristas salientes;
6. reducir el grado de entrada de sus sucesores;
7. insertar los sucesores que lleguen a grado cero;
8. repetir hasta vaciar la cola.

> **Idea de Kahn:**  
> Una tarea puede ejecutarse cuando ya no conserva dependencias pendientes.

---

### 3.8.19. Grados de entrada en Kahn

Supongamos:

```text
A → C
B → C
C → D
```

Grados iniciales:

| Vértice | Grado de entrada |
|---|---:|
| A | 0 |
| B | 0 |
| C | 2 |
| D | 1 |

Fuentes iniciales:

```text
A, B
```

Al procesar `A`:

```text
grado_entrada[C] = 1
```

Al procesar `B`:

```text
grado_entrada[C] = 0
```

Entonces `C` queda disponible.

---

### 3.8.20. Cola de disponibles

La colección de fuentes puede implementarse mediante:

- cola FIFO;
- pila;
- cola de prioridad;
- conjunto ordenado.

Cada estructura puede producir un orden diferente.

#### Cola FIFO

Respeta el orden de inserción.

#### Pila

Prioriza la fuente añadida más recientemente.

#### Cola de prioridad

Permite elegir, por ejemplo, el identificador menor:

```text
A antes que B antes que C
```

Para una wiki educativa resulta útil una cola de prioridad o una lista ordenada, porque hace la ejecución determinista.

---

### 3.8.21. Pseudocódigo de Kahn

```text
KAHN(grafo):

    para cada vértice v:
        grado_entrada[v] =
            número de aristas que llegan a v

    disponibles =
        vértices con grado_entrada igual a 0

    orden = []

    mientras disponibles no esté vacío:

        u = extraer un vértice disponible
        añadir u a orden

        para cada sucesor v de u:

            grado_entrada[v] -= 1

            si grado_entrada[v] == 0:
                insertar v en disponibles

    si tamaño(orden) != |V|:
        existe un ciclo

    devolver orden
```

No es necesario eliminar físicamente las aristas del grafo.

Basta con actualizar sus grados de entrada.

---

### 3.8.22. Ejemplo paso a paso de Kahn

Grafo:

```text
A → C
B → C
B → D
C → E
D → E
```

Grados iniciales:

```text
A = 0
B = 0
C = 2
D = 1
E = 2
```

Disponibles:

```text
[A, B]
```

#### Paso 1: procesar A

Orden:

```text
[A]
```

Se reduce:

```text
C: 2 → 1
```

Disponibles:

```text
[B]
```

#### Paso 2: procesar B

Orden:

```text
[A, B]
```

Se reducen:

```text
C: 1 → 0
D: 1 → 0
```

Disponibles:

```text
[C, D]
```

#### Paso 3: procesar C

Orden:

```text
[A, B, C]
```

Se reduce:

```text
E: 2 → 1
```

#### Paso 4: procesar D

Orden:

```text
[A, B, C, D]
```

Se reduce:

```text
E: 1 → 0
```

#### Paso 5: procesar E

Orden final:

```text
A, B, C, D, E
```

---

### 3.8.23. Detección de ciclos con Kahn

Si la cola queda vacía antes de procesar todos los vértices, el grafo contiene un ciclo.

Ejemplo:

```text
A → B → C → A
```

Grados de entrada:

```text
A = 1
B = 1
C = 1
```

No existe ninguna fuente inicial.

La cola comienza vacía y no puede procesarse ningún vértice.

En un ejemplo con una parte acíclica y otra cíclica, Kahn procesa la parte acíclica, pero deja sin ordenar los vértices bloqueados por el ciclo.

Criterio:

```text
si número de vértices procesados < |V|:
    existe un ciclo dirigido
```

---

### 3.8.24. Ordenamiento topológico mediante DFS

También puede obtenerse un orden topológico mediante búsqueda en profundidad.

La idea es:

1. ejecutar DFS;
2. terminar de explorar todos los sucesores de un vértice;
3. añadir el vértice a una lista al finalizar;
4. invertir la lista de finalización.

Un vértice se añade después de todos sus sucesores.

Al invertir el resultado, aparece antes que ellos.

> **Idea de DFS:**  
> Registrar los vértices al terminar y leer el postorden en sentido inverso.

---

### 3.8.25. Postorden inverso

Supongamos:

```text
A → B → D
A → C → D
```

Una DFS desde `A` puede finalizar en el orden:

```text
D, B, C, A
```

Al invertir:

```text
A, C, B, D
```

se obtiene un orden topológico válido.

Otro recorrido de vecinos puede generar:

```text
A, B, C, D
```

Los dos órdenes son correctos.

El resultado depende del orden de exploración cuando existen vértices incomparables.

---

### 3.8.26. Estados de color en DFS

Para detectar ciclos dirigidos se utilizan tres estados.

```text
BLANCO → no visitado
GRIS   → actualmente en la pila recursiva
NEGRO  → completamente procesado
```

Al explorar:

```text
u → v
```

#### `v` blanco

Se continúa la DFS.

#### `v` gris

Existe una arista hacia un ancestro activo.

Se ha encontrado un ciclo dirigido.

#### `v` negro

El sucesor ya terminó y no indica un ciclo activo.

---

### 3.8.27. Pseudocódigo con DFS

```text
ORDEN_TOPOLOGICO_DFS(grafo):

    estado[v] = BLANCO para todo v
    finalizados = []

    para cada vértice v:

        si estado[v] == BLANCO:
            visitar(v)

    invertir finalizados
    devolver finalizados


VISITAR(u):

    estado[u] = GRIS

    para cada sucesor v de u:

        si estado[v] == GRIS:
            ciclo detectado

        si estado[v] == BLANCO:
            visitar(v)

    estado[u] = NEGRO
    añadir u a finalizados
```

Si se detecta una arista hacia un vértice gris, no debe devolverse un orden topológico.

---

### 3.8.28. Kahn frente a DFS

| Característica | Kahn | DFS |
|---|---|---|
| Idea principal | Eliminar fuentes | Invertir finalizaciones |
| Estructura | Cola o prioridad | Pila recursiva o explícita |
| Información principal | Grados de entrada | Estados de visita |
| Detección de ciclo | Faltan vértices por procesar | Arista hacia un vértice gris |
| Visualización | Muy intuitiva para tareas | Muy ligada al recorrido DFS |
| Niveles paralelos | Naturales | Requieren cálculo adicional |
| Orden determinista | Depende de la cola | Depende del orden de vecinos |
| Complejidad | `O(V + E)` | `O(V + E)` |

Kahn suele ser especialmente claro para explicar planificación de tareas.

DFS conecta directamente con el apartado de búsqueda en profundidad.

---

### 3.8.29. Detección de ciclos dirigidos

Detectar ciclos es esencial porque una dependencia cíclica representa un bloqueo lógico.

Ejemplo:

```text
A necesita B
B necesita C
C necesita A
```

Ninguna tarea puede comenzar.

Un ciclo puede detectarse mediante:

- Kahn;
- DFS con colores;
- búsqueda de componentes fuertemente conectadas;
- funciones específicas de una biblioteca.

En un DAG válido, toda componente fuertemente conectada tiene tamaño uno y no contiene un bucle propio.

---

### 3.8.30. Dependencias imposibles y bloqueos

Un ciclo puede representar:

- tareas que se esperan mutuamente;
- módulos que se importan de forma circular;
- recursos bloqueados;
- estados de control mal diseñados;
- una receta de ejecución imposible;
- dependencias de lanzamiento incorrectas;
- configuración circular.

Ejemplo:

```text
localizar robot
      ↓
cargar mapa corregido
      ↓
ejecutar optimización
      ↓
localizar robot
```

El modelo debe revisarse.

La solución no consiste en escoger arbitrariamente un vértice del ciclo. Es necesario cambiar las dependencias o introducir una condición inicial externa.

---

### 3.8.31. Reducción y cierre transitivo

En un DAG pueden existir aristas redundantes.

Ejemplo:

```text
A → B
B → C
A → C
```

La arista:

```text
A → C
```

no añade una nueva relación de alcanzabilidad, porque ya existe:

```text
A → B → C
```

#### Reducción transitiva

Busca eliminar aristas redundantes conservando la misma alcanzabilidad.

#### Cierre transitivo

Añade una arista `u → v` cuando existe algún camino de `u` a `v`.

Estas operaciones ayudan a distinguir:

```text
dependencias directas
dependencias implícitas
```

La reducción transitiva de un DAG es única.

---

### 3.8.32. Niveles y ejecución paralela

Kahn permite agrupar tareas por niveles.

Todas las fuentes iniciales forman el nivel cero.

Después de eliminarlas, las nuevas fuentes forman el siguiente nivel.

Ejemplo:

```text
Nivel 0: A, B
Nivel 1: C, D
Nivel 2: E
Nivel 3: F, G
```

Las tareas de un mismo nivel no dependen entre sí mediante una ruta que obligue a ordenarlas dentro de ese nivel.

Por tanto, pueden ser candidatas a ejecución paralela, siempre que:

- existan recursos suficientes;
- no compartan recursos incompatibles;
- no haya restricciones externas;
- sus efectos sean independientes.

El DAG describe precedencias, pero no modela por sí solo todos los conflictos de recursos.

---

### 3.8.33. Camino crítico en un DAG

Si cada tarea tiene una duración, puede calcularse la ruta de mayor duración acumulada.

Esta ruta se denomina **camino crítico**.

Las tareas del camino crítico determinan la duración mínima posible del proyecto bajo paralelismo ideal.

Ejemplo:

```text
A(2) → C(5) → E(4)
B(3) → D(2) → E(4)
```

Duraciones:

```text
A → C → E = 2 + 5 + 4 = 11
B → D → E = 3 + 2 + 4 = 9
```

El primer camino es crítico.

En un DAG, muchos problemas de rutas pueden resolverse eficientemente siguiendo un orden topológico.

---

### 3.8.34. Aplicaciones en robótica

Los DAG aparecen en diferentes niveles de un sistema robótico.

#### Planificación de tareas

Representar acciones y prerrequisitos:

```text
detectar objeto
      ↓
estimar pose
      ↓
planificar agarre
      ↓
cerrar pinza
      ↓
transportar
```

#### Robots industriales

Coordinar operaciones de:

- soldadura;
- ensamblaje;
- inspección;
- alimentación de piezas;
- cambio de herramienta;
- control de calidad.

#### Automatización

Ejecutar etapas de una célula respetando dependencias entre máquinas.

#### Procesamiento sensorial

Organizar una tubería:

```text
captura
  ↓
filtrado
  ↓
detección
  ↓
seguimiento
  ↓
decisión
```

#### Misiones

Ordenar objetivos parciales:

```text
despegar
localizar zona
inspeccionar
capturar datos
regresar
aterrizar
```

#### Multi-robot

Distribuir tareas con precedencias entre distintos robots.

#### Comprobaciones previas

Impedir que una acción se active antes de verificar:

- batería;
- comunicaciones;
- sensores;
- mapa;
- localización;
- seguridad.

---

### 3.8.35. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `08_orden_topologico.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/08_orden_topologico.py)

El script está guardado en:

```text
Grafos/03_algoritmos/08_orden_topologico.py
```

Este archivo se encarga de:

1. definir las tareas representadas por los vértices;
2. crear las dependencias dirigidas;
3. construir el DAG;
4. calcular los grados de entrada;
5. identificar las fuentes iniciales;
6. ejecutar el algoritmo de Kahn;
7. mantener una cola de prioridad determinista;
8. obtener un orden topológico;
9. calcular niveles de dependencia;
10. detectar si el orden es único;
11. detectar dependencias circulares;
12. obtener un segundo orden mediante DFS;
13. validar los órdenes calculados;
14. comparar los resultados con NetworkX;
15. registrar los estados necesarios para mostrar el proceso.

En este apartado solo se hace referencia al script que crea el grafo y calcula el orden topológico. No se incluye ni se referencia el archivo encargado de dibujar la animación.

#### Definición de las tareas

La función `obtener_tareas_orden_topologico()` asocia cada vértice con una tarea robótica:

```python
def obtener_tareas_orden_topologico():
    """
    Devuelve las tareas representadas por los vértices.
    """

    return {
        "A": "Encender sistemas",
        "B": "Comprobar batería",
        "C": "Cargar mapa",
        "D": "Inicializar sensores",
        "E": "Verificar comunicaciones",
        "F": "Localizar robot",
        "G": "Planificar ruta",
        "H": "Activar navegación",
        "I": "Detectar objeto",
        "J": "Planificar agarre",
        "K": "Transportar objeto",
        "L": "Depositar objeto",
    }
```

Las doce tareas son:

| Vértice | Tarea |
|---|---|
| A | Encender sistemas |
| B | Comprobar batería |
| C | Cargar mapa |
| D | Inicializar sensores |
| E | Verificar comunicaciones |
| F | Localizar robot |
| G | Planificar ruta |
| H | Activar navegación |
| I | Detectar objeto |
| J | Planificar agarre |
| K | Transportar objeto |
| L | Depositar objeto |

El identificador corto facilita el trabajo algorítmico, mientras que la descripción permite interpretar cada vértice como una tarea real.

#### Nombres compactos

El script también define etiquetas abreviadas:

```python
def obtener_nombres_cortos_orden_topologico():
    """
    Devuelve etiquetas compactas para el dibujo del grafo.
    """

    return {
        "A": "Encender",
        "B": "Batería",
        "C": "Mapa",
        "D": "Sensores",
        "E": "Comunic.",
        "F": "Localizar",
        "G": "Planificar",
        "H": "Navegación",
        "I": "Detectar",
        "J": "Agarre",
        "K": "Transportar",
        "L": "Depositar",
    }
```

Estas etiquetas pertenecen al mismo script del algoritmo y se almacenan como atributos de los vértices. No modifican el resultado del ordenamiento.

---

#### Dependencias dirigidas

La función `obtener_dependencias_orden_topologico()` define las relaciones de precedencia:

```python
def obtener_dependencias_orden_topologico(
    incluir_ciclo=False,
):
    """
    Devuelve las dependencias dirigidas del ejemplo.

    La arista u→v significa que la tarea u debe terminar antes de v.

    El modo opcional añade L→F y crea el ciclo:

        F→G→H→I→J→K→L→F
    """

    dependencias = [
        ("A", "D"),
        ("A", "E"),

        ("B", "E"),
        ("B", "H"),

        ("C", "F"),
        ("C", "G"),

        ("D", "F"),
        ("D", "I"),

        ("E", "H"),

        ("F", "G"),

        ("G", "H"),

        ("H", "I"),
        ("H", "K"),

        ("I", "J"),

        ("J", "K"),

        ("K", "L"),
    ]

    if incluir_ciclo:
        dependencias.append(("L", "F"))

    return dependencias
```

Cada arista:

```text
u → v
```

significa:

```text
la tarea u debe completarse antes que la tarea v
```

Las dependencias del ejemplo son:

```text
A → D
A → E

B → E
B → H

C → F
C → G

D → F
D → I

E → H

F → G

G → H

H → I
H → K

I → J

J → K

K → L
```

El modo predeterminado no contiene ciclos.

La opción:

```python
incluir_ciclo=True
```

añade:

```text
L → F
```

y crea la dependencia circular:

```text
F → G → H → I → J → K → L → F
```

---

#### Creación del grafo

La función `crear_grafo_orden_topologico()` construye el grafo dirigido:

```python
def crear_grafo_orden_topologico(
    incluir_ciclo=False,
):
    """
    Crea el grafo dirigido de tareas.

    Por defecto es un DAG con varias fuentes iniciales:

        A, B y C

    En el modo opcional se introduce una dependencia circular.
    """

    grafo = nx.DiGraph()

    tareas = obtener_tareas_orden_topologico()
    nombres_cortos = obtener_nombres_cortos_orden_topologico()

    for node, task in tareas.items():
        grafo.add_node(
            node,
            task=task,
            short_name=nombres_cortos[node],
        )

    grafo.add_edges_from(
        obtener_dependencias_orden_topologico(
            incluir_ciclo=incluir_ciclo,
        )
    )

    return grafo
```

Se utiliza:

```python
nx.DiGraph()
```

porque las dependencias tienen dirección.

Cada vértice almacena dos atributos:

```text
task
→ descripción completa

short_name
→ etiqueta compacta
```

Por defecto, el grafo tiene tres fuentes iniciales:

```text
A, B y C
```

Estas tareas no tienen dependencias entrantes y pueden ser seleccionadas desde el comienzo.

---

#### Validación del grafo

La función `validar_grafo_dirigido()` comprueba las condiciones básicas:

```python
def validar_grafo_dirigido(grafo):
    """
    Comprueba que el ejemplo sea un grafo dirigido no vacío.
    """

    if not grafo.is_directed():
        raise ValueError(
            "El ordenamiento topológico requiere un grafo dirigido."
        )

    if grafo.number_of_nodes() == 0:
        raise ValueError(
            "El grafo no puede estar vacío."
        )
```

Se verifica que:

- el grafo sea dirigido;
- exista al menos un vértice.

Un grafo no dirigido no representa correctamente la relación:

```text
u debe ocurrir antes que v
```

---

#### Cola visible y desempate determinista

La función `crear_cola_visible()` devuelve las tareas disponibles ordenadas:

```python
def crear_cola_visible(disponibles):
    """
    Devuelve la cola de prioridad ordenada para mostrarla.

    El montículo interno también usa el identificador del vértice como
    criterio de desempate, por lo que el resultado es determinista.
    """

    return sorted(disponibles)
```

La implementación utiliza un montículo.

Cuando hay varias fuentes disponibles, se selecciona el identificador alfabéticamente menor.

Ejemplo:

```text
disponibles = [C, A, B]
```

La cola visible queda:

```text
[A, B, C]
```

Este criterio no hace que el orden sea único. Solo garantiza que la ejecución sea reproducible.

---

#### Detección de un ciclo dirigido

La función `detectar_ciclo_dirigido()` obtiene las aristas de un ciclo, si existe:

```python
def detectar_ciclo_dirigido(grafo):
    """
    Devuelve una lista de aristas de un ciclo dirigido, si existe.
    """

    try:
        cycle = nx.find_cycle(
            grafo,
            orientation="original",
        )
    except nx.NetworkXNoCycle:
        return []

    return [
        (origin, destination)
        for origin, destination, _ in cycle
    ]
```

Se utiliza:

```python
nx.find_cycle(
    grafo,
    orientation="original",
)
```

La orientación original es importante porque un ciclo dirigido debe respetar el sentido de todas las flechas.

Si no existe ningún ciclo, la función devuelve:

```python
[]
```

---

#### Registro de estados

La función `crear_estado_orden_topologico()` guarda una copia independiente de cada paso:

```python
def crear_estado_orden_topologico(
    grafo,
    initial_in_degrees,
    in_degrees,
    available_nodes,
    processed_nodes,
    order,
    levels,
    processed_edges,
    message,
    phase,
    is_unique,
    multiple_choice_count,
    current_node=None,
    active_edge=None,
    active_successor=None,
    action=None,
    old_in_degree=None,
    new_in_degree=None,
    blocked_nodes=None,
    cycle_edges=None,
):
    """
    Crea una copia independiente de un estado del algoritmo de Kahn.
    """

    return {
        "task_names": nx.get_node_attributes(
            grafo,
            "task",
        ),
        "short_names": nx.get_node_attributes(
            grafo,
            "short_name",
        ),
        "initial_in_degrees": dict(initial_in_degrees),
        "in_degrees": dict(in_degrees),
        "available_nodes": list(
            crear_cola_visible(available_nodes)
        ),
        "processed_nodes": set(processed_nodes),
        "order": list(order),
        "levels": dict(levels),
        "processed_edges": set(processed_edges),
        "current_node": current_node,
        "active_edge": active_edge,
        "active_successor": active_successor,
        "action": action,
        "old_in_degree": old_in_degree,
        "new_in_degree": new_in_degree,
        "blocked_nodes": set(blocked_nodes or set()),
        "cycle_edges": set(cycle_edges or set()),
        "phase": phase,
        "is_unique": is_unique,
        "multiple_choice_count": multiple_choice_count,
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `task_names` | Descripción de las tareas |
| `short_names` | Etiquetas compactas |
| `initial_in_degrees` | Grados de entrada iniciales |
| `in_degrees` | Grados de entrada actuales |
| `available_nodes` | Tareas disponibles |
| `processed_nodes` | Tareas incorporadas al orden |
| `order` | Orden topológico parcial |
| `levels` | Nivel calculado para cada tarea |
| `processed_edges` | Dependencias ya satisfechas |
| `current_node` | Tarea actual |
| `active_edge` | Dependencia examinada |
| `active_successor` | Sucesor afectado |
| `old_in_degree` | Grado anterior |
| `new_in_degree` | Grado actualizado |
| `blocked_nodes` | Tareas bloqueadas por un ciclo |
| `cycle_edges` | Aristas del ciclo detectado |
| `phase` | Fase del algoritmo |
| `is_unique` | Posible unicidad del orden |
| `multiple_choice_count` | Pasos con varias opciones |
| `message` | Explicación del estado |

Las copias son necesarias porque los grados de entrada, la cola y el orden cambian durante la ejecución.

---

#### Algoritmo de Kahn

La función principal es `ejecutar_kahn_por_pasos()`:

```python
def ejecutar_kahn_por_pasos(grafo):
    """
    Ejecuta el algoritmo de Kahn y registra todos sus pasos.

    Se utiliza un montículo para seleccionar alfabéticamente la siguiente
    fuente. Además de producir el orden, se calculan niveles:

        nivel[v] =
            0 para las fuentes iniciales
            1 + máximo nivel de sus predecesores para el resto
    """

    validar_grafo_dirigido(grafo)

    nodes = sorted(grafo.nodes())

    initial_in_degrees = {
        node: grafo.in_degree(node)
        for node in nodes
    }
    in_degrees = dict(initial_in_degrees)

    available_heap = [
        node
        for node in nodes
        if in_degrees[node] == 0
    ]
    heapq.heapify(available_heap)

    levels = {
        node: 0
        for node in available_heap
    }

    processed_nodes = set()
    processed_edges = set()
    order = []
    states = []

    is_unique = True
    multiple_choice_count = 0

    states.append(
        crear_estado_orden_topologico(
            grafo=grafo,
            initial_in_degrees=initial_in_degrees,
            in_degrees=in_degrees,
            available_nodes=available_heap,
            processed_nodes=processed_nodes,
            order=order,
            levels=levels,
            processed_edges=processed_edges,
            message=(
                "Inicialización: A, B y C tienen grado de entrada cero "
                "y pueden comenzar. La cola usa prioridad alfabética."
            ),
            phase="initial",
            is_unique=is_unique,
            multiple_choice_count=multiple_choice_count,
        )
    )

    while available_heap:
        choices_before_selection = len(available_heap)

        if choices_before_selection > 1:
            is_unique = False
            multiple_choice_count += 1

        current = heapq.heappop(available_heap)
        processed_nodes.add(current)
        order.append(current)

        selection_message = (
            f"Se selecciona {current}: "
            f"{grafo.nodes[current]['task']}."
        )

        if choices_before_selection > 1:
            selection_message += (
                f" Había {choices_before_selection} tareas disponibles; "
                "por tanto, el orden topológico no es único."
            )

        states.append(
            crear_estado_orden_topologico(
                grafo=grafo,
                initial_in_degrees=initial_in_degrees,
                in_degrees=in_degrees,
                available_nodes=available_heap,
                processed_nodes=processed_nodes,
                order=order,
                levels=levels,
                processed_edges=processed_edges,
                current_node=current,
                action="select",
                message=selection_message,
                phase="processing",
                is_unique=is_unique,
                multiple_choice_count=multiple_choice_count,
            )
        )

        for successor in sorted(grafo.successors(current)):
            old_in_degree = in_degrees[successor]
            new_in_degree = old_in_degree - 1
            in_degrees[successor] = new_in_degree

            processed_edges.add(
                (current, successor)
            )

            candidate_level = levels.get(current, 0) + 1
            levels[successor] = max(
                levels.get(successor, 0),
                candidate_level,
            )

            if new_in_degree == 0:
                heapq.heappush(
                    available_heap,
                    successor,
                )
                action = "unlock"
                message = (
                    f"{current} satisface la última dependencia de "
                    f"{successor}. {successor} entra en la cola."
                )
            else:
                action = "decrement"
                message = (
                    f"Se satisface {current}→{successor}, pero "
                    f"{successor} conserva {new_in_degree} "
                    "dependencia(s) pendiente(s)."
                )

            states.append(
                crear_estado_orden_topologico(
                    grafo=grafo,
                    initial_in_degrees=initial_in_degrees,
                    in_degrees=in_degrees,
                    available_nodes=available_heap,
                    processed_nodes=processed_nodes,
                    order=order,
                    levels=levels,
                    processed_edges=processed_edges,
                    current_node=current,
                    active_edge=(current, successor),
                    active_successor=successor,
                    action=action,
                    old_in_degree=old_in_degree,
                    new_in_degree=new_in_degree,
                    message=message,
                    phase="processing",
                    is_unique=is_unique,
                    multiple_choice_count=multiple_choice_count,
                )
            )

        states.append(
            crear_estado_orden_topologico(
                grafo=grafo,
                initial_in_degrees=initial_in_degrees,
                in_degrees=in_degrees,
                available_nodes=available_heap,
                processed_nodes=processed_nodes,
                order=order,
                levels=levels,
                processed_edges=processed_edges,
                current_node=current,
                action="finish_node",
                message=(
                    f"Finaliza {current}. El orden parcial contiene "
                    f"{len(order)} tarea(s)."
                ),
                phase="processing",
                is_unique=is_unique,
                multiple_choice_count=multiple_choice_count,
            )
        )

    has_cycle = len(order) != grafo.number_of_nodes()

    if has_cycle:
        blocked_nodes = set(grafo.nodes()) - processed_nodes
        cycle_edges = detectar_ciclo_dirigido(
            grafo.subgraph(blocked_nodes).copy()
        )

        states.append(
            crear_estado_orden_topologico(
                grafo=grafo,
                initial_in_degrees=initial_in_degrees,
                in_degrees=in_degrees,
                available_nodes=[],
                processed_nodes=processed_nodes,
                order=order,
                levels=levels,
                processed_edges=processed_edges,
                blocked_nodes=blocked_nodes,
                cycle_edges=cycle_edges,
                action="cycle",
                message=(
                    "La cola está vacía antes de procesar todas las tareas. "
                    "Las tareas moradas están bloqueadas por un ciclo "
                    "dirigido y no existe un orden topológico completo."
                ),
                phase="cycle",
                is_unique=False,
                multiple_choice_count=multiple_choice_count,
            )
        )
    else:
        states.append(
            crear_estado_orden_topologico(
                grafo=grafo,
                initial_in_degrees=initial_in_degrees,
                in_degrees=in_degrees,
                available_nodes=[],
                processed_nodes=processed_nodes,
                order=order,
                levels=levels,
                processed_edges=processed_edges,
                action="finished",
                message=(
                    "Kahn ha procesado todas las tareas. El orden es válido "
                    "y los niveles muestran las ramas potencialmente "
                    "paralelas."
                ),
                phase="finished",
                is_unique=is_unique,
                multiple_choice_count=multiple_choice_count,
            )
        )

    return {
        "states": states,
        "order": order,
        "levels": levels,
        "initial_in_degrees": initial_in_degrees,
        "final_in_degrees": in_degrees,
        "processed_edges": processed_edges,
        "has_cycle": has_cycle,
        "cycle_edges": (
            detectar_ciclo_dirigido(grafo)
            if has_cycle
            else []
        ),
        "blocked_nodes": (
            sorted(set(grafo.nodes()) - processed_nodes)
            if has_cycle
            else []
        ),
        "is_unique": is_unique and not has_cycle,
        "multiple_choice_count": multiple_choice_count,
    }
```

El procedimiento comienza calculando:

```python
grafo.in_degree(node)
```

para cada vértice.

Los grados iniciales son:

| Vértice | Grado de entrada |
|---|---:|
| A | 0 |
| B | 0 |
| C | 0 |
| D | 1 |
| E | 2 |
| F | 2 |
| G | 2 |
| H | 3 |
| I | 2 |
| J | 1 |
| K | 2 |
| L | 1 |

Las fuentes iniciales son:

```text
A, B y C
```

El algoritmo repite:

1. extraer la tarea disponible con menor identificador;
2. añadirla al orden;
3. recorrer sus sucesores;
4. reducir el grado de entrada de cada sucesor;
5. insertar un sucesor cuando su grado llega a cero;
6. actualizar su nivel;
7. registrar el estado resultante.

La actualización de una dependencia sigue:

```python
new_in_degree = old_in_degree - 1
```

Cuando:

```python
new_in_degree == 0
```

la tarea ya no tiene prerrequisitos pendientes y entra en la cola.

#### Cálculo de niveles

Para cada dependencia:

```text
actual → sucesor
```

se calcula:

```python
candidate_level = levels[actual] + 1
```

y se conserva el máximo:

```python
levels[sucesor] = max(
    nivel anterior,
    nivel candidato,
)
```

De esta forma, el nivel representa la profundidad máxima de dependencia.

#### Detección de orden no único

Antes de extraer una tarea se comprueba cuántas opciones existen:

```python
choices_before_selection = len(available_heap)
```

Cuando hay más de una:

```python
is_unique = False
```

En el ejemplo se detectan cinco pasos con varias tareas disponibles.

#### Detección de ciclo mediante Kahn

Al terminar:

```python
has_cycle = len(order) != grafo.number_of_nodes()
```

Si no se han procesado todos los vértices, la cola quedó vacía mientras aún existían tareas con dependencias pendientes.

Las tareas no procesadas se marcan como bloqueadas y se busca un ciclo dentro de ese subgrafo.

---

#### Orden topológico mediante DFS

El script calcula una segunda solución mediante `ejecutar_orden_topologico_dfs()`:

```python
def ejecutar_orden_topologico_dfs(grafo):
    """
    Obtiene un segundo orden topológico mediante DFS.

    Estados:
    - blanco: no visitado;
    - gris: activo en la pila;
    - negro: finalizado.

    Una arista hacia un vértice gris detecta un ciclo dirigido.
    """

    color = {
        node: "blanco"
        for node in grafo.nodes()
    }
    postorder = []
    cycle_edge = None

    def visitar(node):
        nonlocal cycle_edge

        color[node] = "gris"

        for successor in sorted(grafo.successors(node)):
            if color[successor] == "gris":
                cycle_edge = (node, successor)
                return False

            if (
                color[successor] == "blanco"
                and not visitar(successor)
            ):
                return False

        color[node] = "negro"
        postorder.append(node)

        return True

    for node in sorted(grafo.nodes()):
        if color[node] == "blanco":
            if not visitar(node):
                return {
                    "has_cycle": True,
                    "cycle_edge": cycle_edge,
                    "order": [],
                    "postorder": postorder,
                }

    order = list(reversed(postorder))

    return {
        "has_cycle": False,
        "cycle_edge": None,
        "order": order,
        "postorder": postorder,
    }
```

Se utilizan tres estados:

```text
blanco
→ no visitado

gris
→ activo en la pila recursiva

negro
→ completamente finalizado
```

Una arista hacia un vértice gris indica un ciclo dirigido.

Cuando un vértice termina se añade al postorden.

El orden topológico se obtiene invirtiendo:

```python
order = list(reversed(postorder))
```

Para el DAG predeterminado, DFS obtiene otro orden válido:

```text
C → B → A → E → D → F → G → H → I → J → K → L
```

Que sea diferente al orden de Kahn confirma que el orden topológico no es único.

---

#### Validación del orden

La función `validar_orden_topologico()` comprueba que una secuencia sea válida:

```python
def validar_orden_topologico(grafo, order):
    """
    Comprueba que el orden incluya todos los vértices y respete cada arista.
    """

    if len(order) != grafo.number_of_nodes():
        return False

    if set(order) != set(grafo.nodes()):
        return False

    position = {
        node: index
        for index, node in enumerate(order)
    }

    return all(
        position[origin] < position[destination]
        for origin, destination in grafo.edges()
    )
```

Primero verifica que:

- aparezcan todos los vértices;
- no falte ninguna tarea;
- no se repitan ni se añadan vértices externos.

Después crea:

```text
posición[vértice]
```

y comprueba para cada arista:

```text
posición[origen] < posición[destino]
```

Si una dependencia incumple la condición, el orden se rechaza.

---

#### Niveles mediante NetworkX

La función `calcular_niveles_con_networkx()` utiliza generaciones topológicas:

```python
def calcular_niveles_con_networkx(grafo):
    """
    Calcula niveles mediante las generaciones topológicas de NetworkX.
    """

    levels = {}

    for level, generation in enumerate(
        nx.topological_generations(grafo)
    ):
        for node in generation:
            levels[node] = level

    return levels
```

Cada generación contiene tareas que pueden habilitarse en el mismo nivel una vez eliminadas las generaciones anteriores.

Este cálculo actúa como referencia independiente para los niveles calculados manualmente.

---

#### Comprobación con NetworkX

La función `comprobar_con_networkx()` compara las implementaciones:

```python
def comprobar_con_networkx(
    grafo,
    resultado_kahn,
    resultado_dfs,
):
    """
    Compara la implementación con NetworkX.

    En el DAG normal también se compara el orden lexicográfico producido
    por Kahn y los niveles topológicos.
    """

    is_dag_networkx = nx.is_directed_acyclic_graph(grafo)

    checks = {
        "cycle_detection_matches": (
            resultado_kahn["has_cycle"]
            == (not is_dag_networkx)
        ),
        "dfs_cycle_detection_matches": (
            resultado_dfs["has_cycle"]
            == (not is_dag_networkx)
        ),
    }

    if is_dag_networkx:
        networkx_order = list(
            nx.lexicographical_topological_sort(
                grafo,
                key=lambda node: node,
            )
        )
        networkx_levels = calcular_niveles_con_networkx(
            grafo
        )

        checks.update(
            {
                "kahn_order_is_valid": validar_orden_topologico(
                    grafo,
                    resultado_kahn["order"],
                ),
                "dfs_order_is_valid": validar_orden_topologico(
                    grafo,
                    resultado_dfs["order"],
                ),
                "lexicographical_order_matches": (
                    resultado_kahn["order"]
                    == networkx_order
                ),
                "levels_match": (
                    resultado_kahn["levels"]
                    == networkx_levels
                ),
                "all_vertices_processed": (
                    len(resultado_kahn["order"])
                    == grafo.number_of_nodes()
                ),
            }
        )
    else:
        checks.update(
            {
                "kahn_order_is_partial": (
                    len(resultado_kahn["order"])
                    < grafo.number_of_nodes()
                ),
                "blocked_nodes_exist": bool(
                    resultado_kahn["blocked_nodes"]
                ),
                "cycle_edges_exist": bool(
                    resultado_kahn["cycle_edges"]
                ),
            }
        )

    return checks
```

En el DAG normal se verifica que:

- Kahn no detecte un ciclo;
- DFS no detecte un ciclo;
- el orden de Kahn sea válido;
- el orden de DFS sea válido;
- el orden lexicográfico coincida con NetworkX;
- los niveles coincidan con las generaciones topológicas;
- se procesen todos los vértices.

En el modo con ciclo se verifica que:

- Kahn detecte el bloqueo;
- DFS detecte una arista hacia un vértice gris;
- el orden de Kahn sea parcial;
- existan tareas bloqueadas;
- se identifiquen aristas del ciclo.

---

#### Agrupación por niveles

La función `agrupar_por_nivel()` organiza las tareas:

```python
def agrupar_por_nivel(levels):
    """
    Agrupa los vértices que pueden habilitarse en el mismo nivel.
    """

    groups = {}

    for node, level in levels.items():
        groups.setdefault(level, []).append(node)

    return {
        level: sorted(nodes)
        for level, nodes in sorted(groups.items())
    }
```

El resultado del ejemplo es:

```text
Nivel 0: A, B, C
Nivel 1: D, E
Nivel 2: F
Nivel 3: G
Nivel 4: H
Nivel 5: I
Nivel 6: J
Nivel 7: K
Nivel 8: L
```

Las tareas del mismo nivel son candidatas a ejecutarse en paralelo, siempre que no existan conflictos externos de recursos.

---

#### Resultado calculado

El orden obtenido por Kahn es:

```text
A → B → C → D → E → F → G → H → I → J → K → L
```

El orden no es único:

```text
¿Orden único? No
```

Número de pasos en los que existía más de una opción:

```text
5
```

El segundo orden obtenido mediante DFS es:

```text
C → B → A → E → D → F → G → H → I → J → K → L
```

Ambos respetan todas las dependencias.

En el modo opcional, la arista:

```text
L → F
```

crea el ciclo:

```text
F → G → H → I → J → K → L → F
```

y no puede obtenerse un orden topológico completo.

> **Idea clave:**  
> Kahn selecciona tareas sin dependencias pendientes. DFS construye el orden a partir del postorden inverso. Los dos métodos producen secuencias válidas cuando el grafo es acíclico y detectan el problema cuando existe una dependencia circular.

---

### 3.8.36. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `08_orden_topologico.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/08_orden_topologico.png)

![Resultado final del ordenamiento topológico](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/08_orden_topologico.png)

La imagen presenta el estado final del algoritmo de Kahn.

En el panel izquierdo aparecen las doce tareas con:

```text
grado de entrada actual / inicial
nivel topológico
```

Todos los grados actuales son cero porque las dependencias ya han sido satisfechas.

En el grafo:

- los vértices azules representan tareas procesadas;
- las flechas verdes representan dependencias satisfechas;
- las etiquetas superiores muestran `in=0`;
- las etiquetas `niv` indican el nivel de cada tarea.

En la parte inferior, la cola de disponibles aparece vacía porque el algoritmo ha terminado.

El orden construido es:

```text
A → B → C → D → E → F → G → H → I → J → K → L
```

Debajo de cada tarea se muestra su nivel:

```text
n0, n0, n0, n1, n1, n2, n3, n4, n5, n6, n7, n8
```

El resumen indica:

```text
Procesadas: 12/12
Disponibles: 0
Orden no único
Elecciones múltiples detectadas: 5
```

> **Interpretación:**  
> La imagen muestra una secuencia válida, pero no la única posible. Las tres fuentes iniciales y otras coincidencias posteriores permiten intercambiar algunas tareas sin violar las dependencias.

---

### 3.8.37. Vídeo o demostración visual

[08_orden_topologico.webm](https://github.com/user-attachments/assets/6cd7bbc1-59ad-4e87-9091-6645587920a6)

El vídeo muestra la ejecución completa del algoritmo de Kahn, desde el cálculo inicial de los grados de entrada hasta la validación del orden final.

Durante la animación se observa:

1. la creación del DAG de tareas;
2. el cálculo del grado de entrada de cada vértice;
3. la identificación de `A`, `B` y `C` como fuentes;
4. la inserción de las fuentes en la cola;
5. la selección alfabética de la siguiente tarea;
6. la incorporación de la tarea al orden;
7. la eliminación conceptual de sus dependencias salientes;
8. la reducción del grado de entrada de los sucesores;
9. la aparición de nuevas tareas disponibles;
10. el cálculo progresivo de los niveles;
11. la detección de pasos con varias opciones;
12. el crecimiento del orden topológico;
13. el procesamiento de las doce tareas;
14. el vaciado de la cola;
15. la validación del orden completo.

Cuando se satisface una dependencia aparece una operación como:

```text
Eliminar conceptualmente A→D:
entrada(D) 1 → 0
```

Cuando el grado llega a cero:

```text
D entra en la cola de tareas disponibles
```

Los colores permiten seguir el estado:

```text
Gris
→ tarea pendiente

Amarillo
→ tarea disponible

Rojo
→ tarea actual

Azul
→ tarea procesada

Verde
→ dependencia satisfecha
```

El panel inferior muestra simultáneamente:

```text
cola de tareas disponibles
orden topológico construido
```

La animación también señala cuándo existen varias fuentes disponibles. Esto explica visualmente por qué el resultado no es único.

Al finalizar se obtiene:

```text
12 tareas procesadas
0 tareas disponibles
orden completo y validado
5 pasos con varias opciones
```

El vídeo puede grabarse también con:

```python
incluir_ciclo = True
```

En ese modo se añade `L→F`. La cola termina vacía antes de procesar todos los vértices, las tareas bloqueadas aparecen en morado y se resalta el ciclo dirigido.

> **Idea visual principal:**  
> Una tarea solo entra en la cola cuando todas sus dependencias han sido satisfechas. Si la cola queda vacía y todavía quedan tareas pendientes, existe una dependencia circular y no puede construirse un orden topológico completo.

---

### 3.8.38. Complejidad

Tanto Kahn como DFS procesan cada vértice y cada arista un número constante de veces.

Complejidad temporal:

```text
O(V + E)
```

Memoria adicional:

```text
O(V)
```

sin contar la representación del grafo.

#### Kahn

Almacena:

- grados de entrada;
- cola de disponibles;
- orden resultante.

#### DFS

Almacena:

- estado de cada vértice;
- pila recursiva o explícita;
- lista de finalización.

Si Kahn utiliza una cola de prioridad para obtener el menor vértice disponible, la complejidad puede expresarse como:

```text
O((V + E) log V)
```

debido a las operaciones del montículo.

---

### 3.8.39. Grafos desconectados

Un DAG puede tener varias componentes débiles.

Ejemplo:

```text
A → B

C → D → E

F
```

Sigue siendo posible obtener un orden topológico de todos los vértices.

Una secuencia válida es:

```text
A, B, C, D, E, F
```

Pero también existen muchas intercalaciones.

Kahn comienza con las fuentes de todas las componentes:

```text
A, C, F
```

DFS debe iniciarse desde cada vértice todavía no visitado.

Un vértice aislado es simultáneamente fuente y sumidero.

---

### 3.8.40. Errores comunes

| Error | Consecuencia |
|---|---|
| Ignorar la dirección de las aristas | Se interpretan mal las dependencias |
| Confundir un ciclo no dirigido con uno dirigido | Se rechaza un DAG válido |
| Aplicar orden topológico a un grafo con ciclos | Se obtiene una secuencia inválida |
| No calcular todos los grados de entrada | Faltan fuentes iniciales |
| Reducir dos veces el grado por la misma arista | Una tarea puede liberarse antes de tiempo |
| Modificar el grafo original sin querer | Se pierde la estructura de dependencias |
| No incluir vértices aislados | El orden queda incompleto |
| No comprobar `len(orden) == V` | Puede pasar desapercibido un ciclo |
| Considerar único cualquier orden devuelto | Puede haber múltiples soluciones |
| Usar una estructura no determinista sin documentarlo | El resultado cambia entre ejecuciones |
| Confundir grado de entrada cero con grado total cero | Se ignoran fuentes con sucesores |
| Añadir un vértice antes de satisfacer todos sus requisitos | Se viola una dependencia |
| En DFS, no distinguir gris y negro | Se detectan ciclos incorrectamente |
| Invertir mal el postorden | Se devuelve el orden contrario |
| Confundir predecesor directo con cualquier ancestro | Se almacenan aristas redundantes |
| Suponer que tareas del mismo nivel siempre pueden ejecutarse juntas | Puede haber conflictos de recursos |
| Confundir un DAG de tareas con un árbol | Un vértice puede tener varios predecesores |
| Utilizar Union-Find para detectar ciclos dirigidos | El método clásico no resuelve este problema |
| Tratar un orden topológico como planificación temporal completa | Faltan duraciones y recursos |
| Eliminar una dependencia circular sin revisar el modelo | Puede ocultarse un error lógico |

---

### 3.8.41. Relación con otros algoritmos

#### BFS

Kahn recuerda a una BFS porque utiliza una cola, pero no recorre por distancia.

La cola contiene tareas sin dependencias pendientes.

#### DFS

El segundo método de ordenamiento utiliza directamente los tiempos de finalización de DFS.

#### Caminos mínimos en DAG

Una vez calculado el orden topológico, pueden relajarse las aristas siguiendo ese orden.

Esto permite resolver caminos mínimos en:

```text
O(V + E)
```

incluso con pesos negativos, siempre que el grafo siga siendo acíclico.

#### Componentes fuertemente conectadas

Si un grafo dirigido contiene ciclos, puede condensarse cada componente fuerte en un único vértice.

El grafo de condensación resultante siempre es un DAG.

#### Programación dinámica

Muchos problemas sobre DAG se resuelven procesando los vértices en orden topológico para garantizar que los subproblemas anteriores ya estén calculados.

---

### 3.8.42. Relación con ROS 2, automatización y robots industriales

Un DAG puede representar una capa de planificación sobre herramientas de ejecución.

#### ROS 2 Actions

Las acciones permiten ejecutar tareas de larga duración con:

- objetivo;
- realimentación;
- resultado;
- cancelación.

El DAG puede decidir qué acción se habilita después de completar otras.

#### Nodos de procesamiento

Una tubería de percepción puede modelarse mediante dependencias entre productores y consumidores de datos.

#### Launch y configuración

Las dependencias de inicialización pueden indicar:

```text
iniciar controlador
→ activar hardware
→ iniciar localización
→ lanzar navegación
```

#### Robots industriales

Una célula puede contener tareas de varios equipos:

```text
cinta transportadora
cámara
robot manipulador
herramienta
estación de inspección
```

El DAG define precedencias entre operaciones.

Debe recordarse que los mecanismos reales de ROS 2 no forman necesariamente un DAG global. Pueden existir comunicaciones recurrentes, bucles de control y estados persistentes.

El DAG se utiliza para modelar la dependencia entre tareas de alto nivel.

---

### 3.8.43. Relación con Graph SLAM

Un DAG de tareas y un grafo de poses representan relaciones diferentes.

#### DAG de tareas

```text
vértices → tareas
aristas  → precedencias
sin ciclos dirigidos
objetivo → obtener un orden de ejecución
```

#### Grafo de poses

```text
vértices → poses
aristas  → mediciones relativas
los ciclos son valiosos
objetivo → optimizar las poses
```

En Graph SLAM, un cierre de bucle aporta una restricción adicional que ayuda a corregir la deriva.

Eliminar todos los ciclos para convertir el grafo de poses en un DAG haría perder información importante.

Un sistema puede combinar ambos modelos:

```text
DAG de misión
→ ordena las tareas de alto nivel

Grafo de poses
→ estima geométricamente la trayectoria
```

---

### 3.8.44. Correctitud intuitiva

#### Kahn

En cada paso se selecciona una fuente.

Como su grado de entrada es cero, no existe ninguna tarea pendiente que deba aparecer antes.

Por tanto, colocarla a continuación es seguro.

Después se eliminan conceptualmente sus aristas. El subgrafo restante sigue siendo un DAG.

El proceso continúa hasta ordenar todos los vértices.

#### DFS

Un vértice se añade a la lista de finalización únicamente después de terminar todos sus sucesores.

Por tanto, en la lista de finalización aparece después que ellos.

Al invertir la lista, el vértice aparece antes que sus sucesores, respetando las aristas.

La ausencia de aristas hacia vértices grises garantiza que no existe un ciclo dirigido.

---

### 3.8.45. Resumen del apartado

Ideas principales:

- Un DAG es un grafo dirigido sin ciclos dirigidos.
- Las aristas pueden representar dependencias o precedencias.
- Una fuente tiene grado de entrada cero.
- Un sumidero tiene grado de salida cero.
- Todo DAG finito no vacío tiene una fuente y un sumidero.
- Las dependencias definen un orden parcial.
- Un orden topológico respeta todas las aristas.
- Un DAG puede tener varios órdenes válidos.
- El orden es único si solo existe una elección en cada paso.
- Un grafo admite orden topológico si y solo si es acíclico.
- Kahn elimina fuentes progresivamente.
- Kahn mantiene grados de entrada y una cola de disponibles.
- Si Kahn no procesa todos los vértices, existe un ciclo.
- DFS obtiene el orden invirtiendo los tiempos de finalización.
- Una arista hacia un vértice gris indica un ciclo dirigido.
- Ambos métodos tienen complejidad `O(V + E)`.
- Los niveles permiten identificar tareas potencialmente paralelas.
- Un orden topológico no sustituye a una planificación temporal con recursos.
- Los DAG se aplican a tareas, automatización y procesamiento.
- En robótica pueden organizar misiones y acciones.
- ROS 2 Actions puede ejecutar tareas decididas por una capa de dependencias.
- Un DAG de tareas no debe confundirse con un grafo de poses.
- En Graph SLAM, los ciclos son útiles y no deben eliminarse.

---

### 3.8.46. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza aristas dirigidas, grados de entrada y salida |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce grafos dirigidos y acíclicos |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Proporciona la base para entender ciclos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | El DAG puede representarse con sucesores y grados de entrada |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Kahn utiliza una estructura de cola |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | DFS permite obtener un orden topológico |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#35-otros-algoritmos-de-caminos-mínimos) | La programación dinámica usa dependencias entre subproblemas |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | Contrasta conectividad no dirigida con dependencias dirigidas |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Continúa con algoritmos sobre grafos dirigidos |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | Permite modelar dependencias entre acciones |
| [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas) | Contrasta flujos acíclicos con transiciones recurrentes |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Distingue un DAG de tareas de un grafo de restricciones |

---

### 3.8.47. Siguiente lectura recomendada

Después de estudiar DAG y ordenamiento topológico, las siguientes lecturas recomendadas son:

1. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos)  
   Para estudiar cómo transportar una cantidad a través de una red dirigida.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para relacionar dependencias con secuencias de acciones.

3. [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)  
   Para comparar un flujo acíclico con un sistema que puede regresar a estados anteriores.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam)  
   Para analizar por qué los ciclos son indeseables en dependencias, pero valiosos en estimación de poses.

> **Idea de continuidad:**  
> El orden topológico organiza tareas respetando precedencias. El siguiente apartado estudiará cómo maximizar el transporte de una magnitud a través de una red con capacidades.

---

---

<a id="3-9-flujo-maximo-y-cortes-minimos"></a>

## 3.9. Flujo máximo y cortes mínimos

Los problemas de **flujo máximo** estudian cuánto puede transportarse a través de una red desde una **fuente** hasta un **sumidero** cuando cada conexión tiene una capacidad limitada.

A diferencia de los algoritmos de caminos mínimos, aquí no se busca una única ruta óptima.

El flujo puede repartirse entre muchos caminos al mismo tiempo.

Ejemplos:

- enviar datos por una red de comunicaciones;
- transportar mercancías entre almacenes;
- distribuir agua por tuberías;
- modelar tráfico en carreteras;
- asignar tareas a robots;
- repartir recursos entre estaciones;
- conectar trabajadores con puestos compatibles;
- calcular cuellos de botella;
- identificar conexiones críticas.

Cada arista dirigida:

```text
u → v
```

tiene una capacidad:

```text
c(u, v)
```

y transporta un flujo:

```text
f(u, v)
```

que debe cumplir:

```text
0 ≤ f(u, v) ≤ c(u, v)
```

Además, salvo en la fuente y el sumidero, el flujo que entra en un vértice debe ser igual al flujo que sale.

> **Idea principal:**  
> El flujo máximo mide la mayor cantidad total que puede pasar desde la fuente hasta el sumidero respetando las capacidades y la conservación del flujo.

---

### 3.9.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC39["3.9. Flujo máximo y cortes mínimos"]

    SEC3 --> SEC39

    SEC39 --> NET["Red de flujo"]
    SEC39 --> FEAS["Flujo factible"]
    SEC39 --> RES["Red residual"]
    SEC39 --> AUG["Caminos aumentantes"]
    SEC39 --> FF["Ford-Fulkerson"]
    SEC39 --> EK["Edmonds-Karp"]
    SEC39 --> CUT["Cortes s-t"]
    SEC39 --> TH["Teorema flujo máximo-corte mínimo"]
    SEC39 --> APP["Aplicaciones"]
    SEC39 --> CODE["Código, imagen y vídeo"]

    NET --> CAP["Capacidades"]
    FEAS --> CONS["Conservación"]
    RES --> REV["Aristas residuales inversas"]
    AUG --> BOT["Cuello de botella"]
    CUT --> MINCUT["Corte mínimo"]
    APP --> ROB["Robótica y coordinación"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC39 section;
    class NET,FEAS,RES,AUG,FF,EK,CUT,TH,APP,CODE,CAP,CONS,REV,BOT,MINCUT,ROB item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC39 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos" "Ir a 3.9. Flujo máximo y cortes mínimos"
    click NET "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#394-red-de-flujo" "Ir a 3.9.4. Red de flujo"
    click FEAS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#399-flujo-factible" "Ir a 3.9.9. Flujo factible"
    click RES "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3914-red-residual" "Ir a 3.9.14. Red residual"
    click AUG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3918-camino-aumentante" "Ir a 3.9.18. Camino aumentante"
    click FF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3922-método-de-ford-fulkerson" "Ir a 3.9.22. Ford-Fulkerson"
    click EK "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3926-algoritmo-de-edmonds-karp" "Ir a 3.9.26. Edmonds-Karp"
    click CUT "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3929-cortes-s-t" "Ir a 3.9.29. Cortes s-t"
    click TH "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3932-teorema-de-flujo-máximo-y-corte-mínimo" "Ir al teorema"
    click APP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3934-aplicaciones-generales" "Ir a aplicaciones"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3938-aplicaciones-en-robótica" "Ir a robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3941-código-del-apartado" "Ir al código"
```

---

### 3.9.2. Objetivo del apartado

El objetivo de este apartado es comprender cómo modelar una red con capacidades y cómo calcular el mayor flujo posible entre una fuente y un sumidero.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué es una red de flujo?
- ¿Qué representan la fuente y el sumidero?
- ¿Qué diferencia existe entre capacidad y flujo?
- ¿Qué es un flujo factible?
- ¿Qué significa conservar el flujo?
- ¿Cómo se calcula el valor total de un flujo?
- ¿Qué es una red residual?
- ¿Por qué aparecen aristas inversas?
- ¿Qué es un camino aumentante?
- ¿Qué representa el cuello de botella?
- ¿Cómo funciona Ford-Fulkerson?
- ¿Por qué el resultado puede depender de los caminos elegidos?
- ¿Cómo selecciona caminos Edmonds-Karp?
- ¿Qué complejidad tiene Edmonds-Karp?
- ¿Qué es un corte entre la fuente y el sumidero?
- ¿Cómo se calcula la capacidad de un corte?
- ¿Por qué todo flujo está limitado por cualquier corte?
- ¿Qué afirma el teorema de flujo máximo y corte mínimo?
- ¿Cómo se obtiene un corte mínimo a partir de la red residual?
- ¿Qué relación existe con emparejamiento bipartito?
- ¿Cómo se modelan varias fuentes y varios sumideros?
- ¿Cómo se modelan capacidades en vértices?
- ¿Cómo se aplican estos algoritmos a redes, logística, tráfico y robótica?
- ¿Qué limitaciones tiene un modelo estático de flujo?

---

### 3.9.3. Motivación: transportar una cantidad por una red

Supongamos que varios almacenes y estaciones de transferencia forman una red logística.

```text
Fuente
  ↓
Almacenes intermedios
  ↓
Centro de destino
```

Cada conexión tiene una capacidad máxima.

Ejemplo:

```text
S → A = 10 unidades/hora
S → B = 8 unidades/hora
A → T = 6 unidades/hora
B → T = 7 unidades/hora
A → B = 3 unidades/hora
```

No basta con seleccionar una sola ruta.

El transporte puede repartirse:

```text
S → A → T
S → B → T
S → A → B → T
```

La pregunta es:

```text
¿Cuál es la máxima cantidad total que puede llegar de S a T?
```

El resultado depende de todas las capacidades y de los cuellos de botella de la red.

---

### 3.9.4. Red de flujo

Una red de flujo es un grafo dirigido:

```text
G = (V, E)
```

con:

- una fuente `s`;
- un sumidero `t`;
- una capacidad no negativa en cada arista.

La capacidad se representa como:

```text
c(u, v) ≥ 0
```

La fuente genera el flujo.

El sumidero recibe el flujo.

Los vértices intermedios lo redistribuyen.

Una arista inexistente puede considerarse con capacidad cero:

```text
c(u, v) = 0
```

---

### 3.9.5. Fuente y sumidero

#### Fuente

La fuente suele representarse mediante:

```text
s
```

Es el vértice desde el que se envía la cantidad.

En el modelo clásico no necesita conservar el flujo porque actúa como origen neto.

#### Sumidero

El sumidero suele representarse mediante:

```text
t
```

Es el vértice que recibe el flujo.

Actúa como destino neto.

Normalmente se exige:

```text
s ≠ t
```

Ejemplos de interpretación:

| Modelo | Fuente | Sumidero |
|---|---|---|
| Red de datos | Servidor emisor | Servidor receptor |
| Logística | Almacén de origen | Centro de destino |
| Agua | Depósito | Zona de consumo |
| Tráfico | Entrada de la red | Salida |
| Multi-robot | Pool de tareas | Tareas completadas |

---

### 3.9.6. Capacidades

La capacidad de una arista indica cuánto puede transportar como máximo.

```text
c(u, v)
```

Ejemplos:

- megabits por segundo;
- paquetes por segundo;
- vehículos por hora;
- litros por minuto;
- cajas por turno;
- tareas por unidad de tiempo;
- energía por intervalo;
- robots permitidos en un corredor.

Una capacidad no es un coste.

En caminos mínimos, un peso puede representar distancia o tiempo.

En flujo máximo, la capacidad representa una limitación superior.

```text
peso de camino
→ se suma para medir una ruta

capacidad
→ limita cuánto puede atravesar una conexión
```

---

### 3.9.7. Flujo de una arista

El flujo asignado a una arista es:

```text
f(u, v)
```

Debe respetar:

```text
0 ≤ f(u, v) ≤ c(u, v)
```

Ejemplo:

```text
capacidad = 10
flujo = 7
```

Puede escribirse visualmente como:

```text
7/10
```

donde:

```text
flujo/capacidad
```

La capacidad residual disponible es:

```text
10 - 7 = 3
```

Una arista está **saturada** cuando:

```text
f(u, v) = c(u, v)
```

---

### 3.9.8. Diferencia entre flujo y capacidad

| Concepto | Significado |
|---|---|
| Capacidad | Máximo permitido |
| Flujo | Cantidad utilizada |
| Capacidad residual | Cantidad adicional que todavía puede enviarse |

Ejemplo:

```text
A → B
flujo/capacidad = 4/9
```

Entonces:

```text
flujo actual = 4
capacidad máxima = 9
capacidad residual directa = 5
```

La capacidad pertenece al problema.

El flujo es la solución que se está construyendo.

---

### 3.9.9. Flujo factible

Un flujo es **factible** si cumple todas las restricciones.

#### Restricción de capacidad

Para cada arista:

```text
0 ≤ f(u, v) ≤ c(u, v)
```

#### Conservación del flujo

Para cada vértice intermedio:

```text
flujo entrante = flujo saliente
```

No puede aparecer ni desaparecer flujo dentro de un vértice intermedio.

La fuente y el sumidero son las excepciones.

---

### 3.9.10. Conservación del flujo

Sea un vértice intermedio `v`.

La suma de flujos entrantes es:

```text
Σ f(u, v)
u
```

La suma de flujos salientes es:

```text
Σ f(v, w)
w
```

La conservación exige:

```text
Σ f(u, v) = Σ f(v, w)
u             w
```

Ejemplo:

```text
A → V = 4
B → V = 3
```

Entrada total:

```text
7
```

Entonces las aristas salientes deben transportar en total:

```text
7
```

Por ejemplo:

```text
V → C = 5
V → D = 2
```

---

### 3.9.11. Valor de un flujo

El valor total del flujo se representa mediante:

```text
|f|
```

Puede calcularse como el flujo neto que sale de la fuente:

```text
|f| =
Σ f(s, v) - Σ f(v, s)
v            v
```

También equivale al flujo neto que entra en el sumidero.

En redes donde no hay aristas que entren en la fuente:

```text
|f| = Σ f(s, v)
       v
```

Ejemplo:

```text
S → A = 6
S → B = 5
```

Valor:

```text
|f| = 11
```

---

### 3.9.12. Flujo máximo

Un flujo máximo es un flujo factible cuyo valor es mayor o igual que el de cualquier otro flujo factible.

Formalmente:

```text
f* = arg max |f|
```

El objetivo no es saturar todas las aristas.

Tampoco es maximizar cada camino por separado.

El objetivo es maximizar la cantidad neta que alcanza el sumidero.

Algunas aristas pueden conservar capacidad libre aunque el flujo global ya sea máximo.

---

### 3.9.13. Por qué una estrategia local puede fallar

Podría parecer suficiente enviar tanto como sea posible por el primer camino encontrado.

Sin embargo, una elección temprana puede bloquear una distribución mejor.

Ejemplo conceptual:

```text
S → A → T
 \  ↓
  → B → T
```

Una ruta puede utilizar una arista compartida necesaria para otra combinación más eficiente.

Por eso el algoritmo necesita poder:

```text
corregir decisiones anteriores
```

La red residual y las aristas inversas permiten realizar esas correcciones.

---

### 3.9.14. Red residual

La red residual representa cuánto flujo adicional puede enviarse y cuánto flujo anterior puede cancelarse.

Para una arista original:

```text
u → v
```

con capacidad:

```text
c(u, v)
```

y flujo:

```text
f(u, v)
```

la capacidad residual directa es:

```text
c_f(u, v) = c(u, v) - f(u, v)
```

Además aparece una capacidad residual inversa:

```text
c_f(v, u) = f(u, v)
```

La red residual cambia después de cada aumento.

---

### 3.9.15. Arista residual directa

La arista residual directa indica cuánto flujo adicional puede enviarse por la arista original.

Ejemplo:

```text
A → B
flujo/capacidad = 6/10
```

Capacidad residual directa:

```text
10 - 6 = 4
```

Todavía pueden enviarse cuatro unidades más de `A` a `B`.

Si la arista está saturada:

```text
10/10
```

su capacidad residual directa es cero y no puede utilizarse en un nuevo camino aumentante.

---

### 3.9.16. Arista residual inversa

La arista residual inversa permite cancelar parte del flujo enviado anteriormente.

Ejemplo:

```text
A → B
flujo = 6
```

En la red residual existe:

```text
B → A
capacidad residual = 6
```

Enviar dos unidades por la arista residual inversa equivale a reducir:

```text
f(A, B): 6 → 4
```

No significa que exista necesariamente una tubería física de `B` a `A`.

Es una operación algorítmica para rehacer una decisión.

---

### 3.9.17. Importancia de las aristas inversas

Las aristas inversas permiten:

- deshacer parcialmente una asignación;
- redirigir flujo;
- liberar capacidad en otra ruta;
- corregir una elección temprana;
- alcanzar el máximo global.

Sin ellas, el algoritmo podría quedar atrapado en una solución factible pero no máxima.

> **Idea clave:**  
> La red residual no representa únicamente capacidad libre. También representa la posibilidad de retirar flujo enviado anteriormente.

---

### 3.9.18. Camino aumentante

Un camino aumentante es un camino desde la fuente hasta el sumidero dentro de la red residual.

Todas sus aristas deben tener capacidad residual positiva.

```text
s → ... → t
```

Si existe un camino aumentante, el flujo actual todavía puede incrementarse.

Si no existe ninguno, el flujo es máximo.

El camino puede incluir:

- aristas residuales directas;
- aristas residuales inversas.

---

### 3.9.19. Cuello de botella

La cantidad que puede añadirse a un camino aumentante está limitada por su menor capacidad residual.

Para un camino:

```text
P = s → v₁ → v₂ → ... → t
```

el cuello de botella es:

```text
Δ = min c_f(u, v)
    (u,v) ∈ P
```

Ejemplo:

```text
capacidades residuales del camino:
7, 3, 8, 5
```

Entonces:

```text
Δ = 3
```

Solo pueden aumentarse tres unidades.

---

### 3.9.20. Actualización del flujo

Después de encontrar un camino aumentante con cuello de botella `Δ`:

#### Arista residual directa

Se incrementa el flujo original:

```text
f(u, v) += Δ
```

#### Arista residual inversa

Se reduce el flujo original opuesto:

```text
f(v, u) -= Δ
```

Después se recalculan las capacidades residuales.

El valor total del flujo aumenta en:

```text
Δ
```

---

### 3.9.21. Ejemplo de aumento

Camino residual:

```text
S → A → B → T
```

Capacidades residuales:

```text
S → A = 7
A → B = 4
B → T = 6
```

Cuello de botella:

```text
min(7, 4, 6) = 4
```

Se añaden cuatro unidades.

Nuevas capacidades residuales directas:

```text
S → A = 3
A → B = 0
B → T = 2
```

También aparecen o aumentan las inversas:

```text
A → S = 4
B → A = 4
T → B = 4
```

---

### 3.9.22. Método de Ford-Fulkerson

Ford-Fulkerson es un método general.

Proceso:

1. inicializar todo el flujo a cero;
2. construir la red residual;
3. buscar un camino aumentante;
4. calcular su cuello de botella;
5. aumentar el flujo;
6. actualizar la red residual;
7. repetir mientras exista un camino aumentante.

Pseudocódigo:

```text
FORD_FULKERSON(G, s, t):

    flujo = 0 en todas las aristas

    mientras exista un camino aumentante P
    desde s hasta t en la red residual:

        Δ = mínimo residual de P

        para cada arista de P:

            si es directa:
                aumentar el flujo

            si es inversa:
                reducir el flujo opuesto

    devolver flujo
```

---

### 3.9.23. Elección del camino en Ford-Fulkerson

Ford-Fulkerson no fija cómo encontrar el camino aumentante.

Puede utilizar:

- DFS;
- BFS;
- una heurística;
- cualquier búsqueda válida.

La elección influye en:

- número de iteraciones;
- evolución intermedia;
- facilidad de explicación;
- rendimiento.

Con capacidades enteras, cada aumento incrementa el valor al menos en una unidad.

Con capacidades reales irracionales, una elección inadecuada puede provocar problemas teóricos de convergencia.

---

### 3.9.24. Complejidad de Ford-Fulkerson

Si todas las capacidades son enteras, una cota habitual es:

```text
O(E · |f*|)
```

donde:

```text
|f*|
```

es el valor del flujo máximo.

Esta cota depende de los valores numéricos de las capacidades.

Por eso Ford-Fulkerson puede ser lento cuando el flujo máximo es grande.

No es una complejidad polinómica respecto al número de bits necesarios para representar las capacidades.

---

### 3.9.25. Camino aumentante mediante DFS

Una implementación sencilla utiliza DFS sobre la red residual.

Ventajas:

- fácil de programar;
- reutiliza el recorrido en profundidad;
- encuentra rápidamente algún camino.

Inconvenientes:

- puede elegir caminos poco convenientes;
- el número de aumentos puede ser grande;
- el comportamiento depende mucho del orden de vecinos.

DFS es útil para introducir Ford-Fulkerson, pero Edmonds-Karp ofrece una política más concreta.

---

### 3.9.26. Algoritmo de Edmonds-Karp

Edmonds-Karp es una implementación de Ford-Fulkerson que utiliza BFS para encontrar cada camino aumentante.

BFS selecciona un camino con el menor número de aristas en la red residual.

Proceso:

```text
red residual
      ↓
BFS desde s
      ↓
camino aumentante más corto en número de aristas
      ↓
cuello de botella
      ↓
actualización del flujo
```

Esta regla hace que el número de aumentos esté acotado polinómicamente.

---

### 3.9.27. Pseudocódigo de Edmonds-Karp

```text
EDMONDS_KARP(G, s, t):

    inicializar flujo a cero

    repetir:

        ejecutar BFS en la red residual

        si t no es alcanzable:
            terminar

        reconstruir el camino usando padres

        Δ = mínimo residual del camino

        para cada arista del camino:

            actualizar flujo directo o inverso

    devolver flujo máximo
```

La BFS necesita almacenar:

```text
visitados
padre
arista utilizada
```

La arista utilizada debe indicar si se recorrió una residual directa o inversa.

---

### 3.9.28. Complejidad de Edmonds-Karp

Complejidad temporal:

```text
O(V · E²)
```

Cada BFS cuesta:

```text
O(V + E)
```

y el número de aumentos está acotado por:

```text
O(V · E)
```

Edmonds-Karp suele ser más predecible que Ford-Fulkerson con DFS.

No es siempre el algoritmo más rápido para redes grandes, pero es muy adecuado para una explicación paso a paso.

---

### 3.9.29. Cortes `s-t`

Un corte `s-t` divide los vértices en dos conjuntos:

```text
S
T
```

que cumplen:

```text
s ∈ S
t ∈ T
S ∪ T = V
S ∩ T = ∅
```

El corte separa la fuente del sumidero.

Las aristas que cruzan de `S` hacia `T` limitan cuánto flujo puede atravesar la separación.

---

### 3.9.30. Capacidad de un corte

La capacidad del corte es la suma de capacidades de las aristas dirigidas desde `S` hacia `T`.

```text
c(S, T) =
Σ c(u, v)
u∈S, v∈T
```

No se suman las aristas dirigidas desde `T` hacia `S`.

Ejemplo:

```text
S = {s, A}
T = {B, t}
```

Aristas de `S` hacia `T`:

```text
s → B = 5
A → B = 3
A → t = 4
```

Capacidad:

```text
5 + 3 + 4 = 12
```

---

### 3.9.31. Por qué un corte limita el flujo

Todo flujo que sale de la fuente y llega al sumidero debe cruzar cualquier corte que los separe.

Por tanto:

```text
valor del flujo ≤ capacidad del corte
```

para cualquier flujo factible y cualquier corte `s-t`.

Si se encuentra:

```text
flujo de valor 15
```

y:

```text
corte de capacidad 15
```

entonces ninguno puede mejorarse:

- el flujo no puede superar el corte;
- el corte no puede tener capacidad menor que el flujo.

Ambos son óptimos.

---

### 3.9.32. Teorema de flujo máximo y corte mínimo

El teorema afirma:

```text
máximo valor de flujo
=
mínima capacidad de un corte s-t
```

Formalmente:

```text
max |f| = min c(S, T)
```

Este resultado conecta dos problemas aparentemente diferentes:

#### Problema primal

Enviar la mayor cantidad posible.

#### Problema dual

Encontrar la separación de menor capacidad entre fuente y sumidero.

El corte mínimo actúa como certificado de que el flujo máximo no puede aumentarse.

---

### 3.9.33. Obtención del corte mínimo desde la red residual

Cuando ya no existe camino aumentante:

1. ejecutar una búsqueda desde `s` en la red residual;
2. marcar todos los vértices alcanzables;
3. formar:

```text
S = vértices alcanzables
T = vértices no alcanzables
```

4. seleccionar las aristas originales de `S` hacia `T`.

Estas aristas están saturadas.

Su capacidad total coincide con el valor del flujo máximo.

La ausencia de camino residual desde `s` hasta `t` garantiza que `t` pertenece a `T`.

---

### 3.9.34. Aplicaciones generales

#### Redes de comunicaciones

Calcular la máxima tasa de datos entre dos puntos cuando los enlaces tienen ancho de banda limitado.

#### Logística

Estimar cuántas unidades pueden transportarse por una red de almacenes y rutas.

#### Tuberías

Determinar el máximo caudal entre un depósito y una zona de consumo.

#### Tráfico

Modelar capacidades máximas de carreteras o intersecciones.

#### Producción

Representar límites entre etapas de fabricación.

#### Distribución eléctrica simplificada

Modelar capacidad máxima de transferencia en una red abstracta.

#### Asignación

Convertir problemas de correspondencia en redes de flujo.

#### Segmentación

Algunas formulaciones de corte mínimo separan regiones de una imagen o de un grafo.

---

### 3.9.35. Emparejamiento bipartito como flujo

Un problema de emparejamiento bipartito puede transformarse en una red.

Supongamos dos conjuntos:

```text
Trabajadores
Tareas
```

Construcción:

1. añadir una superfuente `s`;
2. conectar `s` con cada trabajador con capacidad `1`;
3. conectar cada trabajador con sus tareas compatibles con capacidad `1`;
4. conectar cada tarea con el sumidero `t` con capacidad `1`.

Cada unidad de flujo representa una asignación.

El flujo máximo indica el número máximo de parejas compatibles.

Este modelo puede aplicarse a:

- robots y tareas;
- operarios y puestos;
- sensores y canales;
- vehículos y rutas;
- estudiantes y proyectos.

---

### 3.9.36. Varias fuentes y varios sumideros

El modelo clásico utiliza una sola fuente y un solo sumidero.

Para varias fuentes se añade una **superfuente**:

```text
S*
```

con aristas hacia las fuentes originales.

Para varios sumideros se añade un **supersumidero**:

```text
T*
```

con aristas desde los sumideros originales.

Las capacidades de estas nuevas aristas deben representar los límites correspondientes o ser suficientemente grandes.

Ejemplo:

```text
S* → S1
S* → S2

T1 → T*
T2 → T*
```

Después se resuelve un único problema de flujo entre:

```text
S* y T*
```

---

### 3.9.37. Capacidades en vértices

El modelo clásico limita aristas.

Para limitar cuánto puede atravesar un vértice `v`, puede dividirse en:

```text
v_entrada
v_salida
```

y añadir:

```text
v_entrada → v_salida
```

con capacidad igual al límite del vértice.

Las aristas entrantes se conectan a `v_entrada`.

Las aristas salientes parten de `v_salida`.

Esta transformación permite modelar:

- estaciones con capacidad limitada;
- pasillos con ocupación máxima;
- servidores con carga máxima;
- robots procesadores;
- puntos de recarga;
- intersecciones con límite de paso.

---

### 3.9.38. Aplicaciones en robótica

#### Asignación de robots a tareas

Una red bipartita puede representar compatibilidad entre robots y misiones.

```text
fuente
  ↓
robots
  ↓
tareas
  ↓
sumidero
```

Una capacidad uno limita cada robot a una tarea y cada tarea a un robot.

#### Coordinación de flotas

Las capacidades pueden representar cuántos robots pueden usar un corredor, estación o recurso.

#### Redes de comunicación

Calcular el máximo tráfico de datos entre robots y una estación base.

#### Transporte interno

Modelar robots móviles que trasladan materiales entre zonas.

#### Estaciones de carga

Limitar cuántos robots pueden atenderse simultáneamente.

#### Distribución de recursos

Repartir baterías, herramientas, piezas o paquetes.

#### Exploración multi-robot

Asignar regiones a robots bajo restricciones de disponibilidad.

#### Tuberías o actuadores fluidos

Modelar caudales máximos en sistemas robóticos hidráulicos o neumáticos a nivel abstracto.

---

### 3.9.39. Flujo, tiempo y colisiones

Un flujo máximo estático no describe completamente un sistema de robots en movimiento.

Puede indicar:

```text
cuántos robots por unidad de tiempo
podrían atravesar una red abstracta
```

pero no modela automáticamente:

- posiciones continuas;
- tiempos exactos de entrada;
- colisiones;
- aceleraciones;
- prioridades;
- bloqueos mutuos;
- sentido temporal;
- reservas de celdas;
- replanificación.

Para incorporar el tiempo puede construirse una red expandida temporalmente.

Cada vértice se replica por instante:

```text
v(t)
v(t+1)
v(t+2)
```

Esto aumenta considerablemente el tamaño del grafo.

---

### 3.9.40. Relación con planificación multi-robot

En planificación multi-robot pueden existir dos niveles.

#### Nivel agregado

El flujo estima capacidades:

```text
cuántos robots pueden pasar
cuántas tareas pueden asignarse
cuánto material puede transportarse
```

#### Nivel individual

Un planificador calcula trayectorias concretas y evita conflictos.

El flujo puede servir para:

- asignar recursos;
- seleccionar corredores;
- distribuir demanda;
- calcular límites;
- detectar cuellos de botella.

No sustituye a algoritmos de planificación temporal o de evitación de colisiones.

---

### 3.9.41. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `09_flujo_maximo_corte_minimo.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/09_flujo_maximo_corte_minimo.py)

El script está guardado en:

```text
Grafos/03_algoritmos/09_flujo_maximo_corte_minimo.py
```

Este archivo se encarga de:

1. definir una red de flujo dirigida;
2. asignar capacidades enteras a las aristas;
3. establecer la fuente `S` y el sumidero `T`;
4. inicializar el flujo a cero;
5. construir la red residual;
6. distinguir residuales directas e inversas;
7. buscar caminos aumentantes mediante BFS;
8. ejecutar el algoritmo de Edmonds-Karp;
9. calcular el cuello de botella de cada camino;
10. actualizar el flujo de las aristas originales;
11. cancelar flujo anterior cuando se usa una residual inversa;
12. calcular el valor total del flujo;
13. detectar cuándo ya no existe un camino aumentante;
14. obtener el corte mínimo desde la última BFS residual;
15. comprobar capacidad y conservación del flujo;
16. comparar el flujo máximo y el corte mínimo con NetworkX;
17. registrar todos los estados de la ejecución.

En este apartado solo se muestra y comenta el script que crea la red y realiza los cálculos. No se incluye ni se referencia el código encargado de representar gráficamente los estados.

---

#### Definición de la red de flujo

La función `obtener_aristas_flujo_maximo()` devuelve las aristas y sus capacidades:

```python
def obtener_aristas_flujo_maximo():
    """
    Devuelve las aristas de la red en un orden determinista.

    El ejemplo se ha diseñado para que Edmonds-Karp necesite utilizar
    una arista residual inversa. De esta manera, la animación muestra
    cómo puede corregirse una decisión tomada en un aumento anterior.
    """

    return [
        ("S", "A", 4),
        ("S", "B", 3),
        ("S", "E", 2),
        ("A", "C", 2),
        ("A", "D", 3),
        ("B", "C", 2),
        ("E", "F", 2),
        ("C", "T", 2),
        ("D", "T", 3),
        ("F", "T", 2),
    ]
```

La red contiene diez aristas:

| Arista | Capacidad |
|---|---:|
| `S → A` | 4 |
| `S → B` | 3 |
| `S → E` | 2 |
| `A → C` | 2 |
| `A → D` | 3 |
| `B → C` | 2 |
| `E → F` | 2 |
| `C → T` | 2 |
| `D → T` | 3 |
| `F → T` | 2 |

El ejemplo está diseñado para que el último aumento necesite una **arista residual inversa**. Así puede observarse que la red residual no solo permite añadir flujo, sino también cancelar y redirigir una decisión anterior.

---

#### Creación del grafo dirigido

La función `crear_red_flujo()` construye la red:

```python
def crear_red_flujo():
    """
    Crea una red dirigida con capacidades enteras.

    Fuente:
        S

    Sumidero:
        T

    El flujo máximo esperado es 7.
    """

    grafo = nx.DiGraph()
    aristas = obtener_aristas_flujo_maximo()

    for origen, destino, capacidad in aristas:
        grafo.add_edge(
            origen,
            destino,
            capacity=capacidad,
        )

    grafo.graph["edge_order"] = list(aristas)
    grafo.graph["source"] = SOURCE_NODE
    grafo.graph["sink"] = SINK_NODE

    return grafo
```

Se utiliza:

```python
nx.DiGraph()
```

porque las capacidades se aplican a conexiones dirigidas.

La capacidad se guarda como atributo de cada arista:

```python
capacity=capacidad
```

También se almacenan:

```text
source = S
sink   = T
```

y un orden explícito de aristas. Este orden permite que las búsquedas residuales sean deterministas y produzcan siempre la misma evolución.

---

#### Validación de la red

Antes de ejecutar Edmonds-Karp, `validar_red_flujo()` comprueba las condiciones del ejemplo:

```python
def validar_red_flujo(
    grafo,
    fuente,
    sumidero,
):
    """
    Comprueba las condiciones utilizadas por este ejemplo.

    Para mantener una representación residual inequívoca, el ejemplo no
    admite aristas antiparalelas originales. Las aristas inversas que
    aparecen durante el algoritmo pertenecen a la red residual.
    """

    if not grafo.is_directed():
        raise ValueError(
            "La red de flujo debe ser un grafo dirigido."
        )

    if grafo.number_of_nodes() == 0:
        raise ValueError("La red de flujo no puede estar vacía.")

    if fuente not in grafo:
        raise ValueError(f"La fuente {fuente!r} no existe.")

    if sumidero not in grafo:
        raise ValueError(f"El sumidero {sumidero!r} no existe.")

    if fuente == sumidero:
        raise ValueError(
            "La fuente y el sumidero deben ser distintos."
        )

    for origen, destino, datos in grafo.edges(data=True):
        capacidad = datos.get("capacity")

        if capacidad is None:
            raise ValueError(
                f"La arista {origen}→{destino} no tiene capacidad."
            )

        if capacidad <= 0:
            raise ValueError(
                "Todas las capacidades deben ser positivas."
            )

        if origen == destino:
            raise ValueError(
                "El ejemplo no admite bucles propios."
            )

        if grafo.has_edge(destino, origen):
            raise ValueError(
                "El ejemplo no admite aristas antiparalelas "
                "originales."
            )

    if grafo.in_degree(fuente) != 0:
        raise ValueError(
            "La fuente del ejemplo no debe tener aristas entrantes."
        )

    if grafo.out_degree(sumidero) != 0:
        raise ValueError(
            "El sumidero del ejemplo no debe tener aristas salientes."
        )
```

Se verifica que:

- la red sea dirigida;
- no esté vacía;
- existan la fuente y el sumidero;
- la fuente y el sumidero sean diferentes;
- todas las aristas tengan capacidad;
- las capacidades sean positivas;
- no existan bucles propios;
- no existan aristas originales antiparalelas;
- la fuente no tenga aristas entrantes;
- el sumidero no tenga aristas salientes.

La restricción sobre aristas antiparalelas se utiliza para que cada residual inversa pueda asociarse inequívocamente con su arista original.

---

#### Orden determinista de las aristas

La función `obtener_orden_aristas()` recupera el orden almacenado en el grafo:

```python
def obtener_orden_aristas(grafo):
    """
    Recupera el orden explícito de las aristas originales.
    """

    return list(
        grafo.graph.get(
            "edge_order",
            [
                (
                    origen,
                    destino,
                    datos["capacity"],
                )
                for origen, destino, datos
                in grafo.edges(data=True)
            ],
        )
    )
```

Este orden afecta a la secuencia de vecinos explorada por BFS.

Aunque diferentes caminos aumentantes pueden conducir al mismo flujo máximo, fijar el orden permite reproducir exactamente la misma animación y los mismos cuatro aumentos.

---

#### Inicialización del flujo

La función `inicializar_flujo()` asigna cero a todas las aristas:

```python
def inicializar_flujo(grafo):
    """
    Inicializa a cero el flujo de todas las aristas originales.
    """

    return {
        (origen, destino): 0
        for origen, destino in grafo.edges()
    }
```

El diccionario resultante tiene la forma:

```text
(origen, destino) → flujo actual
```

Inicialmente:

```text
f(u, v) = 0
```

para todas las aristas.

Por tanto, la capacidad residual directa inicial coincide con la capacidad original:

```text
c_f(u, v) = c(u, v)
```

---

#### Cálculo del valor del flujo

La función `calcular_valor_flujo()` calcula el flujo neto que sale de la fuente:

```python
def calcular_valor_flujo(
    grafo,
    flujo,
    fuente,
):
    """
    Calcula el flujo neto que sale de la fuente.
    """

    flujo_saliente = sum(
        flujo[(fuente, destino)]
        for destino in grafo.successors(fuente)
    )

    flujo_entrante = sum(
        flujo[(origen, fuente)]
        for origen in grafo.predecessors(fuente)
    )

    return flujo_saliente - flujo_entrante
```

Se aplica:

```text
flujo saliente de S
-
flujo entrante en S
```

En este ejemplo no existen aristas originales que entren en `S`, pero la fórmula se mantiene de forma general.

El mismo valor debe coincidir con el flujo neto que entra en `T`.

---

#### Representación de un arco residual

La función `crear_arco_residual()` crea una estructura con toda la información necesaria:

```python
def crear_arco_residual(
    origen,
    destino,
    arista_original,
    sentido,
    capacidad_residual,
):
    """
    Crea la representación de una arista residual.

    sentido puede ser:
    - ``directo``: permite aumentar el flujo original;
    - ``inverso``: permite reducir el flujo original.
    """

    return {
        "origin": origen,
        "destination": destino,
        "original_edge": tuple(arista_original),
        "direction": sentido,
        "residual": capacidad_residual,
    }
```

Cada arco residual contiene:

| Campo | Significado |
|---|---|
| `origin` | Origen recorrido en la red residual |
| `destination` | Destino recorrido |
| `original_edge` | Arista original asociada |
| `direction` | `directo` o `inverso` |
| `residual` | Capacidad residual disponible |

Una residual directa permite:

```text
aumentar el flujo original
```

Una residual inversa permite:

```text
reducir el flujo original
```

---

#### Arcos residuales que salen de un vértice

La función `obtener_arcos_residuales_desde()` calcula las conexiones residuales disponibles desde un nodo:

```python
def obtener_arcos_residuales_desde(
    grafo,
    flujo,
    nodo,
):
    """
    Devuelve los arcos residuales positivos que salen de ``nodo``.

    Se respeta el orden original de las aristas para que las BFS sean
    deterministas y la animación siempre produzca los mismos caminos.
    """

    arcos = []

    for origen, destino, capacidad in obtener_orden_aristas(grafo):
        flujo_actual = flujo[(origen, destino)]

        if origen == nodo:
            residual_directo = capacidad - flujo_actual

            if residual_directo > 0:
                arcos.append(
                    crear_arco_residual(
                        origen=origen,
                        destino=destino,
                        arista_original=(origen, destino),
                        sentido="directo",
                        capacidad_residual=residual_directo,
                    )
                )

        if destino == nodo and flujo_actual > 0:
            arcos.append(
                crear_arco_residual(
                    origen=destino,
                    destino=origen,
                    arista_original=(origen, destino),
                    sentido="inverso",
                    capacidad_residual=flujo_actual,
                )
            )

    return arcos
```

Para una arista original:

```text
u → v
```

con capacidad `c` y flujo `f`, se consideran dos posibilidades.

##### Residual directa

Si el vértice actual es `u`:

```text
capacidad residual directa = c - f
```

Se añade únicamente cuando:

```text
c - f > 0
```

##### Residual inversa

Si el vértice actual es `v` y existe flujo positivo:

```text
capacidad residual inversa = f
```

Esta conexión residual se recorre como:

```text
v → u
```

pero continúa asociada a la arista original:

```text
u → v
```

---

#### Construcción completa de la red residual

La función `obtener_todos_arcos_residuales()` reúne todos los arcos residuales positivos:

```python
def obtener_todos_arcos_residuales(
    grafo,
    flujo,
):
    """
    Construye la lista completa de arcos residuales positivos.
    """

    arcos = []

    for nodo in grafo.nodes():
        arcos.extend(
            obtener_arcos_residuales_desde(
                grafo=grafo,
                flujo=flujo,
                nodo=nodo,
            )
        )

    return arcos
```

La red residual no se almacena como un segundo grafo permanente.

Se reconstruye a partir de:

```text
capacidades originales
flujo actual
```

De esta forma siempre refleja el estado más reciente.

---

#### Reconstrucción del camino aumentante

Cuando BFS alcanza el sumidero, `reconstruir_camino_residual()` sigue los padres desde `T` hasta `S`:

```python
def reconstruir_camino_residual(
    padres,
    fuente,
    sumidero,
):
    """
    Reconstruye un camino aumentante a partir de los padres de BFS.
    """

    if sumidero not in padres:
        return []

    camino = []
    actual = sumidero

    while actual != fuente:
        arco = dict(padres[actual])
        camino.append(arco)
        actual = arco["origin"]

    camino.reverse()

    return camino
```

El camino está formado por estructuras residuales completas, no solo por pares de vértices.

Esto es necesario para saber si cada paso debe:

```text
aumentar una arista original
```

o:

```text
reducir una arista original
```

---

#### Formato legible del camino

La función `formatear_camino_residual()` convierte el camino en una secuencia de vértices:

```python
def formatear_camino_residual(camino):
    """
    Devuelve una representación legible de un camino residual.
    """

    if not camino:
        return "—"

    nodos = [camino[0]["origin"]]
    nodos.extend(
        arco["destination"]
        for arco in camino
    )

    return " → ".join(nodos)
```

Ejemplo:

```text
S → B → C → A → D → T
```

Aunque visualmente se muestra como un camino dirigido, el tramo:

```text
C → A
```

es residual inverso y está asociado con la arista original:

```text
A → C
```

---

#### Registro de estados

La función `crear_estado_flujo()` guarda una instantánea completa:

```python
def crear_estado_flujo(
    grafo,
    flujo,
    fuente,
    sumidero,
    message,
    phase,
    augmentation_index,
    queue=None,
    visited=None,
    parents=None,
    current_node=None,
    active_residual_edge=None,
    augmenting_path=None,
    bottleneck=None,
    action=None,
    old_flow=None,
    new_flow=None,
    reachable_nodes=None,
    cut_edges=None,
    cut_capacity=None,
):
    """
    Crea una copia independiente de un estado de Edmonds-Karp.
    """

    return {
        "flows": dict(flujo),
        "residual_arcs": [
            dict(arco)
            for arco in obtener_todos_arcos_residuales(
                grafo,
                flujo,
            )
        ],
        "source": fuente,
        "sink": sumidero,
        "flow_value": calcular_valor_flujo(
            grafo,
            flujo,
            fuente,
        ),
        "augmentation_index": augmentation_index,
        "queue": list(queue or []),
        "visited": set(visited or set()),
        "parents": {
            nodo: dict(arco)
            for nodo, arco in (parents or {}).items()
        },
        "current_node": current_node,
        "active_residual_edge": (
            dict(active_residual_edge)
            if active_residual_edge is not None
            else None
        ),
        "augmenting_path": [
            dict(arco)
            for arco in (augmenting_path or [])
        ],
        "bottleneck": bottleneck,
        "action": action,
        "old_flow": old_flow,
        "new_flow": new_flow,
        "reachable_nodes": set(reachable_nodes or set()),
        "cut_edges": list(cut_edges or []),
        "cut_capacity": cut_capacity,
        "phase": phase,
        "message": message,
    }
```

Cada estado contiene:

| Campo | Información |
|---|---|
| `flows` | Flujo actual de cada arista original |
| `residual_arcs` | Arcos residuales positivos |
| `source` | Fuente |
| `sink` | Sumidero |
| `flow_value` | Valor total del flujo |
| `augmentation_index` | Número de aumento |
| `queue` | Cola de BFS |
| `visited` | Vértices alcanzados por BFS |
| `parents` | Arco residual usado para descubrir cada vértice |
| `current_node` | Vértice actual |
| `active_residual_edge` | Arco residual examinado o actualizado |
| `augmenting_path` | Camino aumentante actual |
| `bottleneck` | Cuello de botella |
| `old_flow` | Flujo anterior de una arista |
| `new_flow` | Flujo actualizado |
| `reachable_nodes` | Lado alcanzable del corte |
| `cut_edges` | Aristas del corte mínimo |
| `cut_capacity` | Capacidad del corte |
| `phase` | Fase de la ejecución |
| `message` | Explicación del paso |

Las copias independientes evitan que los estados anteriores cambien cuando el algoritmo modifica posteriormente el flujo.

---

#### Búsqueda de un camino aumentante con BFS

La función `buscar_camino_aumentante_bfs()` ejecuta una BFS sobre la red residual:

```python
def buscar_camino_aumentante_bfs(
    grafo,
    flujo,
    fuente,
    sumidero,
    states,
    augmentation_index,
):
    """
    Ejecuta una BFS en la red residual y registra sus descubrimientos.

    Devuelve:
    - el camino aumentante, o una lista vacía;
    - el conjunto de vértices alcanzables;
    - el diccionario de padres de la BFS.
    """

    cola = deque([fuente])
    visitados = {fuente}
    padres = {}

    states.append(
        crear_estado_flujo(
            grafo=grafo,
            flujo=flujo,
            fuente=fuente,
            sumidero=sumidero,
            queue=cola,
            visited=visitados,
            parents=padres,
            augmentation_index=augmentation_index,
            message=(
                "Comienza una BFS en la red residual para buscar "
                "un nuevo camino aumentante."
            ),
            phase="bfs",
            action="bfs_start",
        )
    )

    while cola and sumidero not in visitados:
        actual = cola.popleft()

        for arco in obtener_arcos_residuales_desde(
            grafo=grafo,
            flujo=flujo,
            nodo=actual,
        ):
            vecino = arco["destination"]

            if vecino in visitados:
                continue

            visitados.add(vecino)
            padres[vecino] = dict(arco)
            cola.append(vecino)

            direction_text = (
                "directa"
                if arco["direction"] == "directo"
                else "inversa"
            )

            states.append(
                crear_estado_flujo(
                    grafo=grafo,
                    flujo=flujo,
                    fuente=fuente,
                    sumidero=sumidero,
                    queue=cola,
                    visited=visitados,
                    parents=padres,
                    current_node=actual,
                    active_residual_edge=arco,
                    augmentation_index=augmentation_index,
                    message=(
                        f"BFS descubre {vecino} desde {actual} mediante "
                        f"una residual {direction_text} de capacidad "
                        f"{arco['residual']}."
                    ),
                    phase="bfs",
                    action="discover",
                )
            )

            if vecino == sumidero:
                break

    camino = reconstruir_camino_residual(
        padres=padres,
        fuente=fuente,
        sumidero=sumidero,
    )

    return camino, visitados, padres, list(cola)
```

La búsqueda comienza con:

```text
cola = [S]
visitados = {S}
```

Para cada vértice se obtienen únicamente arcos residuales con capacidad positiva.

Cuando se descubre un vecino se guarda el arco residual completo en:

```python
padres[vecino]
```

BFS termina cuando:

- descubre `T`; o
- vacía la cola sin alcanzarlo.

Al final devuelve:

```text
camino aumentante
vértices alcanzables
padres
cola restante
```

La utilización de BFS convierte el método general de Ford-Fulkerson en **Edmonds-Karp**.

---

#### Actualización mediante una residual directa o inversa

La función `actualizar_flujo_con_arco()` modifica el flujo original:

```python
def actualizar_flujo_con_arco(
    flujo,
    arco,
    incremento,
):
    """
    Aplica un incremento sobre una residual directa o inversa.
    """

    arista_original = tuple(arco["original_edge"])
    flujo_anterior = flujo[arista_original]

    if arco["direction"] == "directo":
        flujo_nuevo = flujo_anterior + incremento
    elif arco["direction"] == "inverso":
        flujo_nuevo = flujo_anterior - incremento
    else:
        raise ValueError(
            f"Sentido residual desconocido: {arco['direction']!r}"
        )

    flujo[arista_original] = flujo_nuevo

    return flujo_anterior, flujo_nuevo
```

##### Arco residual directo

```python
flujo_nuevo = flujo_anterior + incremento
```

##### Arco residual inverso

```python
flujo_nuevo = flujo_anterior - incremento
```

La segunda operación cancela parte de una decisión tomada en un aumento anterior.

---

#### Capacidad de un corte

La función `calcular_capacidad_corte()` obtiene las aristas que salen del lado alcanzable:

```python
def calcular_capacidad_corte(
    grafo,
    lado_fuente,
):
    """
    Calcula la capacidad y las aristas de un corte s-t.
    """

    lado_fuente = set(lado_fuente)
    aristas_corte = []

    for origen, destino, datos in grafo.edges(data=True):
        if origen in lado_fuente and destino not in lado_fuente:
            aristas_corte.append(
                (
                    origen,
                    destino,
                    datos["capacity"],
                )
            )

    capacidad = sum(
        capacidad_arista
        for _, _, capacidad_arista in aristas_corte
    )

    return capacidad, aristas_corte
```

Para un conjunto `S` de vértices alcanzables en la última red residual, se seleccionan las aristas originales:

```text
u → v
```

tales que:

```text
u pertenece al lado S
v pertenece al lado T
```

La capacidad del corte es la suma de sus capacidades originales.

No se suman conexiones dirigidas desde el lado `T` hacia el lado `S`.

---

#### Ejecución de Edmonds-Karp

La función principal de cálculo es `ejecutar_edmonds_karp_por_pasos()`:

```python
def ejecutar_edmonds_karp_por_pasos(
    grafo,
    fuente=SOURCE_NODE,
    sumidero=SINK_NODE,
):
    """
    Ejecuta Edmonds-Karp y registra la animación completa.

    Cada iteración realiza:
    1. BFS en la red residual;
    2. reconstrucción del camino aumentante;
    3. cálculo del cuello de botella;
    4. actualización de aristas directas o inversas.

    Al finalizar, la última BFS proporciona el lado alcanzable del corte
    mínimo.
    """

    validar_red_flujo(
        grafo=grafo,
        fuente=fuente,
        sumidero=sumidero,
    )

    flujo = inicializar_flujo(grafo)
    states = []
    augmentations = []
    augmentation_index = 0

    states.append(
        crear_estado_flujo(
            grafo=grafo,
            flujo=flujo,
            fuente=fuente,
            sumidero=sumidero,
            augmentation_index=augmentation_index,
            message=(
                "Inicialización: todas las aristas tienen flujo cero. "
                "La capacidad residual directa coincide con la capacidad."
            ),
            phase="initial",
            action="initial",
        )
    )

    final_reachable = {fuente}
    final_parents = {}

    while True:
        camino, visitados, padres, cola_final = (
            buscar_camino_aumentante_bfs(
                grafo=grafo,
                flujo=flujo,
                fuente=fuente,
                sumidero=sumidero,
                states=states,
                augmentation_index=augmentation_index + 1,
            )
        )

        final_reachable = set(visitados)
        final_parents = dict(padres)

        if not camino:
            states.append(
                crear_estado_flujo(
                    grafo=grafo,
                    flujo=flujo,
                    fuente=fuente,
                    sumidero=sumidero,
                    queue=cola_final,
                    visited=visitados,
                    parents=padres,
                    augmentation_index=augmentation_index,
                    message=(
                        "La BFS no puede alcanzar T. Ya no existe ningún "
                        "camino aumentante y el flujo actual es máximo."
                    ),
                    phase="no_path",
                    action="no_path",
                )
            )
            break

        augmentation_index += 1
        cuello_botella = min(
            arco["residual"]
            for arco in camino
        )

        states.append(
            crear_estado_flujo(
                grafo=grafo,
                flujo=flujo,
                fuente=fuente,
                sumidero=sumidero,
                queue=cola_final,
                visited=visitados,
                parents=padres,
                augmenting_path=camino,
                bottleneck=cuello_botella,
                augmentation_index=augmentation_index,
                message=(
                    f"Camino aumentante {augmentation_index}: "
                    f"{formatear_camino_residual(camino)}."
                ),
                phase="path_found",
                action="path_found",
            )
        )

        states.append(
            crear_estado_flujo(
                grafo=grafo,
                flujo=flujo,
                fuente=fuente,
                sumidero=sumidero,
                augmenting_path=camino,
                bottleneck=cuello_botella,
                augmentation_index=augmentation_index,
                message=(
                    "El cuello de botella es la menor capacidad residual "
                    f"del camino: Δ = {cuello_botella}."
                ),
                phase="bottleneck",
                action="bottleneck",
            )
        )

        used_reverse_edge = False

        for arco in camino:
            old_flow, new_flow = actualizar_flujo_con_arco(
                flujo=flujo,
                arco=arco,
                incremento=cuello_botella,
            )

            if arco["direction"] == "inverso":
                used_reverse_edge = True
                action = "update_reverse"
                explanation = (
                    "La residual inversa cancela parte del flujo "
                    "enviado previamente."
                )
            else:
                action = "update_direct"
                explanation = (
                    "La residual directa aumenta el flujo de la "
                    "arista original."
                )

            original_origin, original_destination = (
                arco["original_edge"]
            )

            states.append(
                crear_estado_flujo(
                    grafo=grafo,
                    flujo=flujo,
                    fuente=fuente,
                    sumidero=sumidero,
                    active_residual_edge=arco,
                    augmenting_path=camino,
                    bottleneck=cuello_botella,
                    augmentation_index=augmentation_index,
                    old_flow=old_flow,
                    new_flow=new_flow,
                    message=(
                        f"Actualizar {original_origin}→"
                        f"{original_destination}: {old_flow} → "
                        f"{new_flow}. {explanation}"
                    ),
                    phase="update",
                    action=action,
                )
            )

        flow_value = calcular_valor_flujo(
            grafo,
            flujo,
            fuente,
        )

        augmentations.append(
            {
                "index": augmentation_index,
                "path": [dict(arco) for arco in camino],
                "bottleneck": cuello_botella,
                "flow_value": flow_value,
                "used_reverse_edge": used_reverse_edge,
            }
        )

        reverse_text = (
            " Se ha utilizado una residual inversa para redirigir "
            "flujo anterior."
            if used_reverse_edge
            else ""
        )

        states.append(
            crear_estado_flujo(
                grafo=grafo,
                flujo=flujo,
                fuente=fuente,
                sumidero=sumidero,
                augmenting_path=camino,
                bottleneck=cuello_botella,
                augmentation_index=augmentation_index,
                message=(
                    f"Finaliza el aumento {augmentation_index}. "
                    f"Valor total del flujo: {flow_value}."
                    f"{reverse_text}"
                ),
                phase="augmentation_complete",
                action="augmentation_complete",
            )
        )

    cut_capacity, cut_edges = calcular_capacidad_corte(
        grafo=grafo,
        lado_fuente=final_reachable,
    )

    states.append(
        crear_estado_flujo(
            grafo=grafo,
            flujo=flujo,
            fuente=fuente,
            sumidero=sumidero,
            visited=final_reachable,
            parents=final_parents,
            reachable_nodes=final_reachable,
            cut_edges=cut_edges,
            cut_capacity=cut_capacity,
            augmentation_index=augmentation_index,
            message=(
                "Los vértices todavía alcanzables desde S forman el "
                "lado S del corte mínimo. Las aristas que salen de ese "
                "conjunto están saturadas."
            ),
            phase="min_cut",
            action="min_cut",
        )
    )

    flow_value = calcular_valor_flujo(
        grafo,
        flujo,
        fuente,
    )

    states.append(
        crear_estado_flujo(
            grafo=grafo,
            flujo=flujo,
            fuente=fuente,
            sumidero=sumidero,
            reachable_nodes=final_reachable,
            cut_edges=cut_edges,
            cut_capacity=cut_capacity,
            augmentation_index=augmentation_index,
            message=(
                f"Resultado final: flujo máximo = {flow_value} y "
                f"capacidad del corte mínimo = {cut_capacity}."
            ),
            phase="finished",
            action="finished",
        )
    )

    return {
        "states": states,
        "flows": dict(flujo),
        "flow_value": flow_value,
        "augmentations": augmentations,
        "reachable_nodes": set(final_reachable),
        "cut_edges": list(cut_edges),
        "cut_capacity": cut_capacity,
        "source": fuente,
        "sink": sumidero,
    }
```

Cada iteración realiza:

1. una BFS en la red residual;
2. la reconstrucción del camino;
3. el cálculo del cuello de botella;
4. la actualización de cada arco del camino;
5. el cálculo del nuevo valor del flujo;
6. el registro del aumento.

El cuello de botella se calcula mediante:

```python
min(
    arco["residual"]
    for arco in camino
)
```

El algoritmo termina cuando la BFS ya no puede alcanzar `T`.

Los vértices visitados por esa última búsqueda constituyen el lado `S` del corte mínimo.

---

#### Aumentos obtenidos

La ejecución produce cuatro caminos aumentantes.

##### Aumento 1

```text
S → A → C → T
Δ = 2
flujo total = 2
```

##### Aumento 2

```text
S → A → D → T
Δ = 2
flujo total = 4
```

##### Aumento 3

```text
S → E → F → T
Δ = 2
flujo total = 6
```

##### Aumento 4

```text
S → B → C → A → D → T
Δ = 1
flujo total = 7
```

El cuarto camino utiliza la residual inversa:

```text
C → A
```

asociada con:

```text
A → C
```

Por tanto:

```text
f(A, C): 2 → 1
```

La unidad cancelada se redirige por:

```text
A → D → T
```

Este paso demuestra por qué una estrategia que solo incrementase aristas directas podría quedarse en una solución no máxima.

---

#### Flujo final

El flujo final de cada arista es:

| Arista | Flujo / capacidad | Residual directa | Residual inversa |
|---|---:|---:|---:|
| `S → A` | `4/4` | 0 | 4 |
| `S → B` | `1/3` | 2 | 1 |
| `S → E` | `2/2` | 0 | 2 |
| `A → C` | `1/2` | 1 | 1 |
| `A → D` | `3/3` | 0 | 3 |
| `B → C` | `1/2` | 1 | 1 |
| `E → F` | `2/2` | 0 | 2 |
| `C → T` | `2/2` | 0 | 2 |
| `D → T` | `3/3` | 0 | 3 |
| `F → T` | `2/2` | 0 | 2 |

El valor total es:

```text
flujo máximo = 7
```

---

#### Corte mínimo calculado

La última BFS residual alcanza:

```text
Lado S = {S, A, B, C}
```

Los vértices no alcanzables son:

```text
Lado T = {D, E, F, T}
```

Las aristas originales que cruzan del lado `S` al lado `T` son:

```text
S → E = 2
A → D = 3
C → T = 2
```

Por tanto:

```text
capacidad del corte
= 2 + 3 + 2
= 7
```

Se obtiene la igualdad:

```text
flujo máximo = capacidad del corte mínimo = 7
```

---

#### Comprobación de factibilidad

La función `comprobar_flujo_factible()` verifica las restricciones:

```python
def comprobar_flujo_factible(
    grafo,
    flujo,
    fuente,
    sumidero,
):
    """
    Comprueba capacidades y conservación del flujo.
    """

    capacity_constraints = all(
        0 <= flujo[(origen, destino)] <= datos["capacity"]
        for origen, destino, datos in grafo.edges(data=True)
    )

    conservation = True

    for node in grafo.nodes():
        if node in {fuente, sumidero}:
            continue

        incoming = sum(
            flujo[(origen, node)]
            for origen in grafo.predecessors(node)
        )
        outgoing = sum(
            flujo[(node, destino)]
            for destino in grafo.successors(node)
        )

        if incoming != outgoing:
            conservation = False
            break

    source_value = calcular_valor_flujo(
        grafo,
        flujo,
        fuente,
    )

    sink_value = sum(
        flujo[(origen, sumidero)]
        for origen in grafo.predecessors(sumidero)
    ) - sum(
        flujo[(sumidero, destino)]
        for destino in grafo.successors(sumidero)
    )

    return {
        "capacity_constraints": capacity_constraints,
        "flow_conservation": conservation,
        "source_sink_values_match": source_value == sink_value,
    }
```

Se comprueba:

##### Restricción de capacidad

```text
0 ≤ f(u, v) ≤ c(u, v)
```

##### Conservación

Para cada vértice intermedio:

```text
flujo entrante = flujo saliente
```

##### Coherencia entre fuente y sumidero

```text
flujo neto que sale de S
=
flujo neto que entra en T
```

---

#### Comprobación de caminos aumentantes restantes

La función `existe_camino_aumentante()` realiza una búsqueda residual final:

```python
def existe_camino_aumentante(
    grafo,
    flujo,
    fuente,
    sumidero,
):
    """
    Comprueba si el sumidero es alcanzable en la red residual.
    """

    cola = deque([fuente])
    visitados = {fuente}

    while cola:
        actual = cola.popleft()

        for arco in obtener_arcos_residuales_desde(
            grafo,
            flujo,
            actual,
        ):
            vecino = arco["destination"]

            if vecino in visitados:
                continue

            if vecino == sumidero:
                return True

            visitados.add(vecino)
            cola.append(vecino)

    return False
```

Si `T` todavía fuese alcanzable, el flujo podría aumentarse.

En el resultado final devuelve:

```text
False
```

lo que confirma que no queda ningún camino aumentante.

---

#### Comparación con NetworkX

La función `comprobar_con_networkx()` valida el resultado completo:

```python
def comprobar_con_networkx(
    grafo,
    resultado,
):
    """
    Compara el resultado con el flujo máximo y corte mínimo de NetworkX.
    """

    fuente = resultado["source"]
    sumidero = resultado["sink"]

    networkx_flow_value = nx.maximum_flow_value(
        grafo,
        fuente,
        sumidero,
        capacity="capacity",
    )

    networkx_cut_value, _ = nx.minimum_cut(
        grafo,
        fuente,
        sumidero,
        capacity="capacity",
    )

    feasibility = comprobar_flujo_factible(
        grafo=grafo,
        flujo=resultado["flows"],
        fuente=fuente,
        sumidero=sumidero,
    )

    cut_edges_saturated = all(
        resultado["flows"][(origen, destino)] == capacidad
        for origen, destino, capacidad in resultado["cut_edges"]
    )

    reverse_augmentation_exists = any(
        augmentation["used_reverse_edge"]
        for augmentation in resultado["augmentations"]
    )

    return {
        **feasibility,
        "maximum_flow_matches_networkx": (
            resultado["flow_value"] == networkx_flow_value
        ),
        "minimum_cut_matches_networkx": (
            resultado["cut_capacity"] == networkx_cut_value
        ),
        "max_flow_equals_min_cut": (
            resultado["flow_value"] == resultado["cut_capacity"]
        ),
        "cut_edges_are_saturated": cut_edges_saturated,
        "no_augmenting_path_remains": not existe_camino_aumentante(
            grafo,
            resultado["flows"],
            fuente,
            sumidero,
        ),
        "reverse_residual_was_used": reverse_augmentation_exists,
    }
```

Las comprobaciones realizadas son:

```text
capacity_constraints
flow_conservation
source_sink_values_match
maximum_flow_matches_networkx
minimum_cut_matches_networkx
max_flow_equals_min_cut
cut_edges_are_saturated
no_augmenting_path_remains
reverse_residual_was_used
```

Todas deben producir:

```text
True
```

> **Idea clave:**  
> Edmonds-Karp aumenta el flujo siguiendo caminos encontrados por BFS. La red residual permite tanto utilizar capacidad libre como cancelar flujo previo. Cuando ya no existe un camino residual entre `S` y `T`, los vértices alcanzables determinan un corte cuya capacidad coincide con el flujo máximo.

---

### 3.9.42. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `09_flujo_maximo_corte_minimo.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/09_flujo_maximo_corte_minimo.png)

![Resultado final de Edmonds-Karp, flujo máximo y corte mínimo](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/09_flujo_maximo_corte_minimo.png)

La imagen muestra el estado final de la red después de cuatro aumentos.

En el panel izquierdo, cada tarjeta presenta:

```text
f/c
→ flujo actual / capacidad

r+
→ residual directa disponible

r-
→ residual inversa disponible
```

Las tarjetas con borde rojo corresponden a las aristas del corte mínimo:

```text
S → E
A → D
C → T
```

En el grafo central se muestran las etiquetas `flujo/capacidad`.

Las aristas azules saturadas transportan toda su capacidad. Las aristas verdes conservan capacidad residual directa. Las aristas rojas forman el corte mínimo.

Los colores de los vértices separan los dos lados del corte:

```text
Lado S
→ S, A, B, C

Lado T
→ D, E, F, T
```

El panel inferior resume:

```text
Flujo máximo = 7
Capacidad del corte mínimo = 7
```

También presenta las tres aristas del corte con sus capacidades:

```text
S → E: 2
A → D: 3
C → T: 2
```

> **Interpretación:**  
> La imagen no solo muestra cuánto circula por cada conexión. También identifica el cuello de botella global de la red: cualquier flujo desde `S` hasta `T` debe atravesar el corte resaltado, cuya capacidad total es siete.

---

### 3.9.43. Vídeo o demostración visual

[09_flujo_maximo_corte_minimo.webm](https://github.com/user-attachments/assets/e3b58526-5519-461f-8f07-5628253c23d3)

El vídeo muestra la ejecución completa de Edmonds-Karp desde el flujo inicial cero hasta la identificación del corte mínimo.

Durante la animación se observa:

1. la creación de la red dirigida;
2. la asignación de capacidades;
3. la inicialización del flujo a cero;
4. la construcción de los arcos residuales directos;
5. el comienzo de una BFS desde `S`;
6. la evolución de la cola FIFO;
7. el descubrimiento de vértices mediante residuales positivas;
8. la llegada al sumidero `T`;
9. la reconstrucción del camino aumentante;
10. el cálculo del cuello de botella;
11. la actualización de cada arista original;
12. el aumento del valor total del flujo;
13. la aparición de residuales inversas;
14. las cuatro iteraciones de Edmonds-Karp;
15. el uso de la residual inversa `C → A`;
16. la reducción de `f(A, C)` de dos a uno;
17. la redirección de una unidad hacia `A → D → T`;
18. la última BFS que no alcanza `T`;
19. la obtención del conjunto residual alcanzable;
20. la separación de los lados `S` y `T`;
21. el resaltado de las aristas del corte mínimo;
22. la comprobación final del teorema.

Los tres primeros caminos aumentantes utilizan únicamente residuales directas:

```text
S → A → C → T
S → A → D → T
S → E → F → T
```

El cuarto camino es:

```text
S → B → C → A → D → T
```

El tramo:

```text
C → A
```

se representa como residual inversa.

La operación equivale a:

```text
arista original: A → C
flujo anterior: 2
flujo nuevo: 1
```

Los colores permiten seguir el proceso:

```text
Verde
→ camino aumentante mediante residual directa

Morado discontinuo
→ tramo residual inverso

Azul
→ arista saturada

Rojo
→ arista del corte mínimo

Amarillo
→ vértice alcanzado por la BFS

Rojo en vértice
→ vértice actual de la búsqueda
```

El panel inferior muestra en cada momento:

```text
cola de BFS
camino aumentante
cuello de botella
número de aumento
valor acumulado del flujo
```

Al finalizar aparece:

```text
Lado S = {S, A, B, C}
Lado T = {D, E, F, T}

Flujo máximo = 7
Corte mínimo = 7
```

> **Idea visual principal:**  
> La red residual permite corregir el reparto del flujo. El algoritmo termina cuando la fuente ya no puede alcanzar el sumidero, y esa última búsqueda proporciona directamente la partición del corte mínimo.

---

### 3.9.44. Integralidad del flujo

Si todas las capacidades son enteras, existe un flujo máximo entero.

Además, Ford-Fulkerson con aumentos enteros mantiene flujos enteros.

Esto permite interpretar cada unidad como un objeto indivisible:

- un robot;
- una tarea;
- un paquete;
- un vehículo;
- una conexión;
- una asignación.

Esta propiedad es fundamental en la reducción de emparejamiento bipartito a flujo máximo.

No significa que toda formulación con restricciones adicionales conserve automáticamente la integralidad.

---

### 3.9.45. Descomposición del flujo

Un flujo factible puede descomponerse en:

- flujos a lo largo de caminos desde `s` hasta `t`;
- circulaciones alrededor de ciclos.

En una solución de flujo máximo, las circulaciones no aumentan el valor neto.

La descomposición ayuda a interpretar:

```text
cuánto se envía por cada ruta efectiva
```

Sin embargo, la representación por caminos no siempre es única.

El algoritmo trabaja normalmente con flujos por arista, no con una lista fija de rutas.

---

### 3.9.46. Flujo máximo con costes

En algunos problemas no basta con maximizar la cantidad.

También se desea minimizar un coste:

```text
coste de transporte
consumo energético
tiempo
riesgo
distancia
```

Entonces aparece el problema de **flujo de coste mínimo**.

Cada arista puede tener:

```text
capacidad
coste por unidad
```

El objetivo puede ser:

```text
enviar una cantidad determinada con coste mínimo
```

o:

```text
obtener flujo máximo y, entre ellos, el de menor coste
```

Este problema es diferente del flujo máximo básico.

---

### 3.9.47. Limitaciones del modelo

El modelo clásico supone:

- capacidades conocidas;
- red estática;
- flujo divisible;
- conservación perfecta;
- ausencia de retardos;
- ausencia de pérdidas;
- una sola magnitud de flujo;
- compatibilidad total entre unidades.

En sistemas reales pueden existir:

- tiempos variables;
- capacidades dependientes del estado;
- pérdidas;
- prioridades;
- múltiples productos;
- restricciones de secuencia;
- incertidumbre;
- fallos de enlaces;
- recursos indivisibles;
- conflictos temporales.

El modelo sigue siendo útil como aproximación y como cota superior.

---

### 3.9.48. Errores comunes

| Error | Consecuencia |
|---|---|
| Confundir capacidad con coste | Se resuelve un problema distinto |
| Buscar una sola ruta | Se desaprovecha el reparto entre caminos |
| Permitir flujo mayor que la capacidad | La solución deja de ser factible |
| No conservar flujo en vértices intermedios | Aparece o desaparece cantidad |
| Olvidar aristas residuales inversas | No pueden corregirse decisiones |
| Modificar solo capacidades originales | La red residual queda incorrecta |
| Usar la menor capacidad original del camino | Debe usarse la capacidad residual |
| No distinguir arista directa e inversa | Se actualiza el flujo en sentido incorrecto |
| Detenerse tras saturar un camino | Pueden existir otros caminos |
| Suponer que toda arista saturada pertenece al corte mínimo | No es necesariamente cierto |
| Sumar aristas de `T` hacia `S` en el corte | La capacidad del corte se calcula mal |
| No verificar alcanzabilidad residual | Se obtiene una partición incorrecta |
| Usar un grafo no dirigido sin transformación | El modelo dirigido queda ambiguo |
| Ignorar aristas antiparalelas | Puede confundirse flujo original y residual |
| No incluir vértices sin aristas | Se altera la red |
| Suponer que Ford-Fulkerson siempre usa BFS | BFS corresponde a Edmonds-Karp |
| Afirmar que cualquier orden de caminos es igual de eficiente | El número de iteraciones puede variar mucho |
| Usar Union-Find para flujo máximo | No mantiene capacidades ni conservación |
| Confundir corte mínimo con árbol de expansión mínima | Son problemas diferentes |
| Interpretar flujo estático como calendario de robots | Faltan tiempo y colisiones |

---

### 3.9.49. Comparación con otros problemas

| Problema | Objetivo principal |
|---|---|
| BFS | Alcanzabilidad y distancia en aristas |
| DFS | Exploración en profundidad y estructura |
| Dijkstra | Camino mínimo desde un origen |
| A* | Camino hacia un objetivo usando heurística |
| Bellman-Ford | Caminos mínimos con pesos negativos |
| Floyd-Warshall | Caminos mínimos entre todos los pares |
| Prim/Kruskal | Conectar todos los vértices con coste total mínimo |
| Union-Find | Mantener componentes disjuntas |
| Orden topológico | Respetar dependencias de un DAG |
| Flujo máximo | Maximizar cantidad de `s` a `t` |
| Corte mínimo | Encontrar el cuello de botella global |

Un camino mínimo optimiza una ruta.

Un flujo máximo combina muchas rutas.

Un corte mínimo identifica la barrera de capacidad que limita el transporte.

---

### 3.9.50. Relación con el apartado de cortes en MST

La propiedad del corte de los árboles de expansión mínima y los cortes `s-t` comparten la idea de separar vértices.

Pero cumplen funciones diferentes.

#### MST

Un corte ayuda a elegir una arista segura de bajo peso.

#### Flujo máximo

Un corte suma capacidades dirigidas de `S` hacia `T`.

```text
MST
→ seleccionar conexiones baratas

Flujo máximo
→ medir el límite de transporte
```

No debe confundirse:

```text
corte mínimo de capacidad
```

con:

```text
árbol de expansión mínima
```

---

### 3.9.51. Relación con Graph SLAM

El flujo máximo no es un algoritmo central de optimización de grafos de poses.

En Graph SLAM:

```text
vértices → poses
aristas  → restricciones geométricas
objetivo → minimizar errores
```

En una red de flujo:

```text
vértices → puntos de transferencia
aristas  → canales con capacidad
objetivo → maximizar cantidad transportada
```

Sin embargo, conceptos relacionados pueden ser útiles en capas auxiliares:

- asignación de observaciones;
- distribución de tareas de procesamiento;
- comunicación entre robots;
- selección de recursos;
- análisis de cuellos de botella;
- coordinación de flotas.

El corte mínimo no corrige poses ni sustituye la optimización no lineal.

---

### 3.9.52. Correctitud intuitiva de los caminos aumentantes

Mientras exista un camino residual desde `s` hasta `t`, puede enviarse una cantidad positiva adicional.

Por tanto, el flujo actual no es máximo.

Cuando no existe ningún camino aumentante:

1. se toman los vértices alcanzables desde `s`;
2. el sumidero queda fuera;
3. las aristas originales desde el conjunto alcanzable al no alcanzable están saturadas;
4. no puede cruzar más flujo;
5. su capacidad coincide con el valor actual.

Así se obtiene un corte con la misma capacidad que el flujo.

Como ningún flujo puede superar ningún corte, ambos son óptimos.

---

### 3.9.53. Resumen del apartado

Ideas principales:

- Una red de flujo es un grafo dirigido con capacidades.
- Existe una fuente y un sumidero.
- El flujo de una arista no puede superar su capacidad.
- En los vértices intermedios se conserva el flujo.
- El valor del flujo mide cuánto llega de la fuente al sumidero.
- El objetivo es maximizar ese valor.
- La red residual representa capacidad libre y capacidad de cancelación.
- Las aristas residuales inversas permiten corregir decisiones anteriores.
- Un camino aumentante conecta `s` con `t` en la red residual.
- El cuello de botella es la menor capacidad residual del camino.
- Ford-Fulkerson aumenta el flujo repetidamente.
- La política de búsqueda de caminos influye en el rendimiento.
- Edmonds-Karp utiliza BFS.
- Edmonds-Karp tiene complejidad `O(VE²)`.
- Un corte `s-t` separa la fuente del sumidero.
- La capacidad del corte suma aristas de `S` hacia `T`.
- Todo flujo está limitado por cualquier corte.
- El flujo máximo coincide con la capacidad del corte mínimo.
- El corte mínimo puede extraerse desde la alcanzabilidad residual.
- El flujo máximo modela redes, logística y tráfico.
- El emparejamiento bipartito puede reducirse a flujo.
- Varias fuentes y sumideros se modelan con supervértices.
- Las capacidades de vértices se modelan dividiendo cada vértice.
- Con capacidades enteras existe un flujo máximo entero.
- En robótica puede ayudar con asignación, coordinación y recursos.
- El flujo estático no modela automáticamente tiempos ni colisiones.
- El flujo máximo no sustituye a Graph SLAM.

---

### 3.9.54. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza vértices, aristas dirigidas y pesos interpretados como capacidades |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Trabaja con grafos dirigidos y ponderados |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Los caminos aumentantes dependen de la alcanzabilidad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | La red necesita capacidad, flujo y residual por arista |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Edmonds-Karp utiliza BFS |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | Ford-Fulkerson puede buscar caminos mediante DFS |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Contrasta coste de una ruta con capacidad de una red |
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#36-árboles-de-expansión-mínima-prim-y-kruskal) | Permite comparar distintos significados de corte |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | La alcanzabilidad residual forma una partición final |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Continúa el estudio de grafos dirigidos |
| [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades) | Cambia de optimización de transporte a análisis estructural |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Las capacidades pueden representar congestión o límites |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | El flujo puede actuar como capa de asignación |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#6-8-slam-multi-robot) | Puede modelar comunicación y distribución de tareas |

---

### 3.9.55. Siguiente lectura recomendada

Después de estudiar flujo máximo y cortes mínimos, las siguientes lecturas recomendadas son:

1. [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades)  
   Para estudiar la importancia estructural de vértices y grupos.

2. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación)  
   Para relacionar capacidades con congestión y accesibilidad.

3. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para distinguir flujo agregado y trayectorias individuales.

4. [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#6-8-slam-multi-robot)  
   Para analizar asignación, comunicación y coordinación entre robots.

> **Idea de continuidad:**  
> El flujo máximo estudia cuánto puede atravesar una red y el corte mínimo identifica su cuello de botella. El siguiente apartado analizará qué vértices son más importantes y cómo se forman comunidades dentro de un grafo.

---

---

<a id="3-10-centralidad-pagerank-y-comunidades"></a>

## 3.10. Centralidad, PageRank y comunidades

Los algoritmos estudiados hasta ahora se han centrado principalmente en:

- recorrer un grafo;
- encontrar caminos;
- conectar vértices;
- mantener componentes;
- ordenar dependencias;
- transportar flujo.

En este apartado cambia la pregunta.

Ya no se busca únicamente cómo desplazarse o cómo conectar la red, sino cómo analizar su **estructura interna**.

Las preguntas principales serán:

```text
¿Qué vértices son más importantes?
¿Qué significa exactamente ser importante?
¿Qué nodos actúan como puentes?
¿Qué lugares están cerca del resto?
¿Qué vértices reciben enlaces desde nodos relevantes?
¿Qué grupos aparecen dentro de la red?
¿Qué conexiones mantienen unidas comunidades diferentes?
```

La palabra **centralidad** agrupa varias métricas que asignan una puntuación a cada vértice.

No existe una única definición universal de importancia.

Un vértice puede ser importante porque:

- tiene muchos vecinos;
- puede alcanzar rápidamente al resto;
- aparece en muchos caminos;
- está conectado con otros vértices importantes;
- recibe enlaces de alta calidad;
- conecta comunidades diferentes.

**PageRank** es una medida de importancia basada en enlaces. Fue diseñada para grafos dirigidos y asigna mayor relevancia a los vértices que reciben conexiones desde otros vértices relevantes.

La **detección de comunidades** busca grupos de vértices con muchas conexiones internas y relativamente pocas conexiones hacia otros grupos.

> **Idea principal:**  
> La centralidad estudia la importancia de cada vértice. PageRank propaga importancia a través de los enlaces. La detección de comunidades estudia la organización del grafo en grupos.

---

### 3.10.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC3["3. Algoritmos fundamentales en grafos"]
    SEC310["3.10. Centralidad, PageRank y comunidades"]

    SEC3 --> SEC310

    SEC310 --> IMP["Importancia de un vértice"]
    SEC310 --> DEG["Centralidad de grado"]
    SEC310 --> CLO["Cercanía"]
    SEC310 --> BET["Intermediación"]
    SEC310 --> EIG["Autovector"]
    SEC310 --> PR["PageRank"]
    SEC310 --> COM["Comunidades"]
    SEC310 --> MOD["Modularidad"]
    SEC310 --> ROB["Aplicaciones en robótica"]
    SEC310 --> CODE["Código, imagen y vídeo"]

    IMP --> CONTEXT["Importancia depende del objetivo"]
    DEG --> INOUT["Grado de entrada y salida"]
    BET --> BRIDGE["Puentes entre regiones"]
    EIG --> QUALITY["Vecinos importantes"]
    PR --> DAMP["Amortiguación y paseo aleatorio"]
    COM --> ALG["Algoritmos de detección"]
    MOD --> LIMIT["Limitaciones y resolución"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC3,SEC310 section;
    class IMP,DEG,CLO,BET,EIG,PR,COM,MOD,ROB,CODE,CONTEXT,INOUT,BRIDGE,QUALITY,DAMP,ALG,LIMIT item;

    click SEC3 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos" "Ir a 3. Algoritmos fundamentales en grafos"
    click SEC310 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades" "Ir a 3.10. Centralidad, PageRank y comunidades"
    click IMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3104-qué-significa-que-un-vértice-sea-importante" "Ir a importancia"
    click DEG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3107-centralidad-de-grado" "Ir a grado"
    click CLO "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31012-centralidad-de-cercanía" "Ir a cercanía"
    click BET "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31016-centralidad-de-intermediación" "Ir a intermediación"
    click EIG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31021-centralidad-de-autovector" "Ir a autovector"
    click PR "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31025-pagerank" "Ir a PageRank"
    click COM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31033-qué-es-una-comunidad" "Ir a comunidades"
    click MOD "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31036-modularidad" "Ir a modularidad"
    click ALG "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31038-algoritmos-de-detección-de-comunidades" "Ir a algoritmos de comunidades"
    click ROB "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31044-aplicaciones-en-robótica" "Ir a aplicaciones en robótica"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#31048-código-del-apartado" "Ir al código"
```

---

### 3.10.2. Objetivo del apartado

El objetivo es comprender varias formas de medir la importancia de los vértices y cómo detectar grupos estructurales dentro de un grafo.

Al finalizar deberías poder responder a preguntas como:

- ¿Qué significa que un vértice sea central?
- ¿Por qué no existe una única centralidad correcta?
- ¿Qué mide la centralidad de grado?
- ¿Qué diferencia existe entre grado de entrada y de salida?
- ¿Qué mide la centralidad de cercanía?
- ¿Qué ocurre con la cercanía en grafos desconectados?
- ¿Qué es la cercanía armónica?
- ¿Qué mide la intermediación?
- ¿Por qué un nodo con pocos vecinos puede tener alta intermediación?
- ¿Qué mide la centralidad de autovector?
- ¿Por qué importa la calidad de los vecinos?
- ¿Qué diferencia existe entre autovector y PageRank?
- ¿Qué representa el modelo del navegante aleatorio?
- ¿Qué es el factor de amortiguación?
- ¿Qué ocurre con los vértices sin salidas?
- ¿Cómo se calcula PageRank iterativamente?
- ¿Qué es una comunidad?
- ¿Qué diferencia existe entre componente conectada y comunidad?
- ¿Qué es la modularidad?
- ¿Cómo funcionan Girvan-Newman, propagación de etiquetas, Louvain y Leiden?
- ¿Por qué diferentes algoritmos pueden devolver particiones distintas?
- ¿Qué limitaciones tiene la detección de comunidades?
- ¿Cómo elegir una métrica según el problema?
- ¿Cómo aplicar estas ideas a mapas topológicos?
- ¿Cómo detectar lugares importantes, cuellos de botella y regiones semánticas?
- ¿Cómo pueden utilizarse en sistemas multi-robot?
- ¿Por qué estas métricas no sustituyen a la optimización de Graph SLAM?

---

### 3.10.3. Motivación: analizar la estructura de una red

Consideremos un mapa topológico:

```text
Habitación A ─ Pasillo central ─ Habitación B
                    │
                 Ascensor
                    │
                Planta baja
```

El pasillo central puede ser importante porque conecta varias zonas.

El ascensor puede tener pocos vecinos, pero ser esencial para desplazarse entre plantas.

Una habitación muy conectada dentro de una planta puede ser importante localmente, aunque no conecte regiones diferentes.

Por tanto, la importancia depende de la pregunta.

```text
Muchos vecinos
→ centralidad de grado

Poca distancia al resto
→ centralidad de cercanía

Muchos caminos pasan por el nodo
→ centralidad de intermediación

Conectado a nodos importantes
→ centralidad de autovector

Recibe enlaces de nodos relevantes
→ PageRank

Pertenece a una región densamente conectada
→ comunidad
```

---

### 3.10.4. Qué significa que un vértice sea importante

La importancia no es una propiedad única ni absoluta.

Depende de:

- la interpretación de los vértices;
- el significado de las aristas;
- la dirección de las conexiones;
- los pesos;
- el objetivo del análisis;
- la escala de interés;
- la forma en que se utiliza la red.

Ejemplo:

```text
Nodo con muchos vecinos
```

puede ser un centro local.

Pero:

```text
Nodo con dos vecinos
```

puede ser el único enlace entre dos regiones grandes.

El primero puede dominar por grado.

El segundo puede dominar por intermediación.

> **Conclusión:**  
> Antes de calcular una centralidad debe definirse qué tipo de importancia es útil para el problema.

---

### 3.10.5. Puntuación y ranking

Una métrica de centralidad asigna a cada vértice:

```text
C(v)
```

donde un valor mayor suele indicar mayor relevancia según esa definición.

Después puede ordenarse:

```text
v₁, v₂, ..., vₙ
```

de mayor a menor puntuación.

Es importante distinguir:

```text
puntuación
```

de:

```text
posición en el ranking
```

Dos vértices pueden tener la misma puntuación.

Además, pequeñas diferencias numéricas no siempre representan diferencias estructurales importantes.

---

### 3.10.6. Centralidad local y centralidad global

#### Centralidad local

Utiliza información cercana al vértice.

Ejemplo:

```text
grado
```

Solo necesita conocer cuántos vecinos tiene el nodo.

#### Centralidad global

Depende de la estructura completa.

Ejemplos:

```text
cercanía
intermediación
autovector
PageRank
```

Un cambio lejano puede modificar estas puntuaciones.

Las métricas globales suelen ser más costosas de calcular, pero capturan relaciones que el grado no detecta.

---

### 3.10.7. Centralidad de grado

En un grafo no dirigido, el grado de `v` es:

```text
deg(v)
```

La centralidad de grado normalizada suele expresarse como:

```text
C_D(v) = deg(v) / (n - 1)
```

donde `n` es el número de vértices.

El valor se encuentra entre:

```text
0 y 1
```

en un grafo simple.

Un valor alto significa que el vértice tiene conexión directa con una gran parte de la red.

---

### 3.10.8. Interpretación de la centralidad de grado

La centralidad de grado mide popularidad o acceso inmediato.

Puede representar:

- número de vecinos de una sala;
- cantidad de carreteras que llegan a una intersección;
- número de robots con los que puede comunicarse otro robot;
- cantidad de conceptos relacionados;
- conexiones directas de una estación;
- número de sensores asociados.

Ventaja:

```text
es simple y local
```

Limitación:

```text
no considera qué ocurre más allá de los vecinos directos
```

Dos vértices con el mismo grado pueden ocupar posiciones globales muy diferentes.

---

### 3.10.9. Grado de entrada y grado de salida

En un grafo dirigido existen dos medidas.

#### Centralidad de entrada

```text
C_in(v) = deg_in(v) / (n - 1)
```

Mide cuántas aristas llegan al vértice.

Puede interpretarse como:

- autoridad;
- popularidad;
- recepción de referencias;
- destino frecuente;
- tarea utilizada por muchas otras.

#### Centralidad de salida

```text
C_out(v) = deg_out(v) / (n - 1)
```

Mide cuántas aristas salen.

Puede interpretarse como:

- capacidad de difusión;
- actividad;
- número de dependencias generadas;
- alcance directo.

La interpretación depende siempre del significado de la dirección.

---

### 3.10.10. Grado ponderado o fuerza

Cuando las aristas tienen pesos, puede calcularse la suma de pesos incidentes.

En un grafo no dirigido:

```text
s(v) = Σ w(v, u)
       u
```

Esta medida suele llamarse:

```text
fuerza del vértice
```

En grafos dirigidos existen:

```text
fuerza de entrada
fuerza de salida
```

Debe interpretarse el peso correctamente.

Si el peso representa:

```text
frecuencia o capacidad
```

una suma alta puede indicar mayor conexión.

Si representa:

```text
distancia, coste o riesgo
```

una suma alta no equivale necesariamente a mayor importancia.

---

### 3.10.11. Ejemplo de grado

Grafo:

```text
    B
    |
C — A — D — E
```

Grados:

```text
deg(A) = 3
deg(D) = 2
deg(B) = 1
deg(C) = 1
deg(E) = 1
```

Con `n = 5`:

```text
C_D(A) = 3/4 = 0,75
C_D(D) = 2/4 = 0,50
```

Según esta métrica, `A` es el nodo más central.

Sin embargo, todavía no se ha analizado cuántos caminos dependen de cada vértice.

---

### 3.10.12. Centralidad de cercanía

La cercanía mide qué tan próximo está un vértice al resto según distancias de caminos mínimos.

Para un grafo conexo:

```text
C_C(v) =
(n - 1) / Σ d(v, u)
          u ≠ v
```

donde:

```text
d(v, u)
```

es la distancia mínima entre `v` y `u`.

Un valor alto significa que el vértice puede alcanzar al resto con pocas etapas o poco coste.

---

### 3.10.13. Interpretación de la cercanía

La cercanía puede representar:

- un lugar desde el que se llega rápidamente al resto;
- una buena ubicación para un almacén;
- una estación central;
- un punto adecuado para difundir información;
- un nodo de coordinación;
- un lugar conveniente para situar un recurso compartido.

En un mapa topológico, un vértice con alta cercanía puede reducir la distancia media hacia las demás regiones.

No tiene por qué tener el mayor grado.

---

### 3.10.14. Cercanía en grafos ponderados y dirigidos

#### Grafo ponderado

La distancia debe calcularse con caminos mínimos ponderados.

Si el peso representa coste:

```text
menor peso acumulado
→ mayor proximidad
```

Si el peso representa similitud o capacidad, puede ser necesario transformarlo antes de usarlo como distancia.

#### Grafo dirigido

Puede distinguirse entre:

```text
distancia desde v hacia el resto
distancia desde el resto hacia v
```

La elección cambia la interpretación.

También pueden existir vértices inalcanzables.

---

### 3.10.15. Grafos desconectados y cercanía armónica

En un grafo desconectado puede ocurrir:

```text
d(v, u) = ∞
```

La fórmula clásica necesita una adaptación.

Una alternativa es la **cercanía armónica**:

```text
H(v) = Σ 1 / d(v, u)
       u ≠ v
```

con:

```text
1 / ∞ = 0
```

La cercanía armónica permite comparar vértices incluso cuando no todos son alcanzables.

También debe considerarse si se desea medir centralidad:

- dentro de cada componente;
- respecto a todo el grafo;
- mediante una normalización específica.

---

### 3.10.16. Centralidad de intermediación

La intermediación mide cuántos caminos mínimos entre otros pares de vértices pasan por `v`.

Se expresa como:

```text
C_B(v) =
Σ σ_st(v) / σ_st
s ≠ v ≠ t
```

donde:

```text
σ_st
```

es el número de caminos mínimos entre `s` y `t`, y:

```text
σ_st(v)
```

es el número de esos caminos que atraviesan `v`.

---

### 3.10.17. Interpretación de la intermediación

Un vértice con alta intermediación puede actuar como:

- puente;
- corredor;
- puerta de enlace;
- intersección crítica;
- mediador;
- punto de transferencia;
- cuello de botella.

En un mapa:

```text
dos zonas grandes
unidas por un único pasillo
```

el pasillo puede tener poco grado, pero alta intermediación.

Eliminarlo puede separar o dificultar la comunicación entre regiones.

---

### 3.10.18. Ejemplo de intermediación

Grafo:

```text
A — B — C — D — E
```

El vértice `C` aparece en los caminos mínimos entre muchos pares:

```text
A y D
A y E
B y D
B y E
```

Por ello tiene alta intermediación.

Los extremos:

```text
A y E
```

tienen intermediación cero, aunque sean necesarios como destinos.

Esto muestra que:

```text
ser importante como intermediario
```

no es lo mismo que:

```text
ser importante como origen o destino
```

---

### 3.10.19. Intermediación de aristas

La misma idea puede aplicarse a una arista:

```text
C_B(e)
```

La intermediación de arista mide cuántos caminos mínimos pasan por esa conexión.

Puede utilizarse para:

- detectar puentes entre grupos;
- identificar enlaces críticos;
- localizar corredores congestionables;
- dividir una red en comunidades;
- estudiar robustez.

El algoritmo de Girvan-Newman elimina progresivamente aristas con alta intermediación.

---

### 3.10.20. Coste de la intermediación

Calcular todos los caminos mínimos de forma ingenua puede ser costoso.

Existen algoritmos especializados, como el de Brandes, que reutilizan información de las búsquedas.

Aun así, en grafos muy grandes puede utilizarse:

- aproximación mediante muestras;
- subconjuntos de fuentes;
- análisis por componentes;
- versiones paralelas;
- actualización incremental.

La intermediación suele ser más costosa que la centralidad de grado.

---

### 3.10.21. Centralidad de autovector

La centralidad de autovector no solo considera cuántos vecinos tiene un vértice.

También considera la importancia de esos vecinos.

La idea recursiva es:

```text
un vértice es importante
si está conectado con vértices importantes
```

Una forma matricial es:

```text
A x = λ x
```

donde:

- `A` es la matriz de adyacencia;
- `x` contiene las centralidades;
- `λ` es un autovalor.

Se utiliza normalmente el autovector asociado al mayor autovalor.

---

### 3.10.22. Interpretación de la centralidad de autovector

Dos vértices pueden tener el mismo grado.

Sin embargo:

```text
uno está conectado con nodos periféricos
otro está conectado con nodos centrales
```

La centralidad de autovector asignará mayor puntuación al segundo.

Esta medida es útil cuando la relevancia se refuerza mutuamente.

Ejemplos:

- prestigio en una red;
- influencia estructural;
- conexión con lugares muy utilizados;
- relación con conceptos importantes;
- pertenencia al núcleo de la red.

---

### 3.10.23. Limitaciones de la centralidad de autovector

Puede presentar dificultades en:

- grafos dirigidos no fuertemente conectados;
- grafos desconectados;
- redes con estructuras dominantes;
- casos en los que la convergencia numérica es delicada.

En un grafo desconectado, la puntuación puede concentrarse en la componente con mayor autovalor.

Esto no significa que los demás vértices carezcan de interés práctico.

La métrica debe interpretarse dentro del contexto de la red.

---

### 3.10.24. Comparación entre grado y autovector

```text
Centralidad de grado
→ cantidad de vecinos

Centralidad de autovector
→ cantidad y calidad estructural de los vecinos
```

Ejemplo conceptual:

```text
Nodo X
→ 5 vecinos periféricos

Nodo Y
→ 3 vecinos muy centrales
```

El grado puede favorecer a `X`.

El autovector puede favorecer a `Y`.

Ninguna contradicción existe: responden preguntas diferentes.

---

### 3.10.25. PageRank

PageRank asigna importancia a los vértices de un grafo dirigido.

La idea básica es:

```text
un enlace desde un vértice importante
transfiere más importancia
que un enlace desde un vértice poco importante
```

Además, la importancia que transmite un vértice se reparte entre sus salidas.

Si `u` tiene muchas aristas salientes, cada una recibe una fracción menor de su PageRank.

---

### 3.10.26. Modelo del navegante aleatorio

PageRank puede interpretarse mediante un navegante que se mueve por el grafo.

En cada paso:

1. con cierta probabilidad sigue una arista saliente;
2. con la probabilidad restante salta a algún vértice.

La puntuación de PageRank representa la probabilidad estacionaria de encontrar al navegante en cada nodo después de muchas transiciones.

Esta interpretación evita que el proceso quede atrapado indefinidamente en ciertas estructuras.

---

### 3.10.27. Fórmula de PageRank

Una forma simplificada es:

```text
PR(v) =
(1 - d) / N
+
d · Σ PR(u) / L(u)
    u→v
```

donde:

- `N` es el número de vértices;
- `d` es el factor de amortiguación;
- `L(u)` es el número de salidas de `u`;
- la suma recorre los vértices que apuntan a `v`.

El primer término representa el salto aleatorio.

El segundo representa la importancia recibida mediante enlaces.

---

### 3.10.28. Factor de amortiguación

El parámetro:

```text
d
```

suele elegirse cercano a uno, pero menor que uno.

Representa la probabilidad de seguir una arista.

Entonces:

```text
1 - d
```

representa la probabilidad de saltar.

El amortiguamiento:

- favorece la convergencia;
- evita trampas estructurales;
- permite alcanzar cualquier vértice;
- reduce la dependencia exclusiva de los enlaces.

El valor debe documentarse porque modifica las puntuaciones.

---

### 3.10.29. Vértices colgantes

Un vértice colgante en PageRank es un nodo con grado de salida cero.

```text
deg_out(v) = 0
```

El navegante no puede seguir ninguna arista desde él.

Una solución habitual es repartir su masa de probabilidad entre todos los vértices, o según el vector de personalización.

Si no se gestiona este caso, puede perderse probabilidad durante la iteración.

---

### 3.10.30. PageRank personalizado

El salto aleatorio no tiene que repartir la probabilidad uniformemente.

Puede utilizarse un vector de personalización:

```text
p(v)
```

que asigne mayor probabilidad de salto a ciertos vértices.

Esto permite orientar PageRank hacia:

- regiones de interés;
- conceptos específicos;
- tareas prioritarias;
- zonas conocidas;
- robots o recursos concretos;
- preferencias del usuario.

El resultado deja de representar una importancia completamente global y pasa a estar condicionado por esa personalización.

---

### 3.10.31. Cálculo iterativo de PageRank

Puede iniciarse con:

```text
PR₀(v) = 1/N
```

Después se actualizan las puntuaciones:

```text
PR₁
PR₂
PR₃
...
```

hasta que el cambio sea pequeño.

Criterio conceptual:

```text
Σ |PR_k(v) - PR_(k-1)(v)| < tolerancia
v
```

También puede fijarse un número máximo de iteraciones.

Al finalizar:

```text
Σ PR(v) = 1
v
```

salvo pequeñas diferencias de precisión numérica.

---

### 3.10.32. PageRank frente a autovector

Ambas métricas propagan importancia, pero no son idénticas.

| Aspecto | Autovector | PageRank |
|---|---|---|
| Idea | Importancia de vecinos importantes | Importancia recibida mediante enlaces |
| Dirección | Depende de la formulación | Diseñado para grafos dirigidos |
| Reparto entre salidas | No necesariamente | Sí |
| Salto aleatorio | No | Sí |
| Vértices colgantes | Pueden ser problemáticos | Se tratan explícitamente |
| Personalización | No es parte del modelo básico | Sí |
| Convergencia | Puede depender de la estructura | El amortiguamiento ayuda |

PageRank puede verse como una variante regularizada de centralidad espectral.

---

### 3.10.33. Qué es una comunidad

Una comunidad es un grupo de vértices con:

```text
muchas conexiones internas
```

y relativamente:

```text
pocas conexiones hacia otros grupos
```

No existe una única definición universal.

Dependiendo del algoritmo, una comunidad puede representar:

- densidad interna;
- similitud;
- persistencia de un paseo aleatorio;
- baja cantidad de cortes;
- afinidad;
- función compartida;
- proximidad semántica.

---

### 3.10.34. Comunidad frente a componente conectada

Una componente conectada está completamente separada de las demás.

```text
no existe ningún camino entre componentes
```

Dos comunidades pueden seguir conectadas mediante algunas aristas.

Ejemplo:

```text
grupo A densamente conectado
        │
     un puente
        │
grupo B densamente conectado
```

Todo el grafo puede formar una sola componente conectada y, al mismo tiempo, contener dos comunidades.

```text
componente
→ conectividad absoluta

comunidad
→ agrupación estructural interna
```

---

### 3.10.35. Partición y comunidades solapadas

Muchos algoritmos producen una partición:

```text
cada vértice pertenece a una sola comunidad
```

Pero en algunos problemas un vértice puede pertenecer a varios grupos.

Ejemplo:

```text
una sala conecta dos zonas funcionales
un concepto pertenece a dos temas
un robot participa en dos equipos
```

Esto conduce a comunidades solapadas.

La salida del algoritmo debe interpretarse según permita:

- particiones exclusivas;
- solapamiento;
- jerarquías;
- múltiples escalas.

---

### 3.10.36. Modularidad

La modularidad evalúa si una partición contiene más aristas internas de las esperadas en un modelo de referencia.

Una forma habitual es:

```text
Q =
1/(2m)
Σ [A_ij - (k_i k_j)/(2m)] · δ(c_i, c_j)
i,j
```

donde:

- `m` es el número de aristas;
- `A_ij` indica la conexión observada;
- `k_i` y `k_j` son grados;
- `c_i` es la comunidad de `i`;
- `δ` vale uno cuando ambos vértices comparten comunidad.

---

### 3.10.37. Interpretación de la modularidad

La modularidad compara:

```text
aristas internas observadas
```

con:

```text
aristas internas esperadas por azar
```

Una modularidad mayor suele indicar una partición más marcada.

Sin embargo:

- no es una probabilidad;
- no garantiza una comunidad real;
- no debe compararse sin cuidado entre redes diferentes;
- puede haber varias particiones con valores muy parecidos;
- optimizarla exactamente puede ser difícil.

La modularidad es una función objetivo, no una verdad absoluta sobre la red.

---

### 3.10.38. Algoritmos de detección de comunidades

Existen varios enfoques.

#### Girvan-Newman

Elimina aristas con alta intermediación.

#### Propagación de etiquetas

Los vértices adoptan etiquetas frecuentes entre sus vecinos.

#### Optimización voraz de modularidad

Fusiona grupos cuando aumenta la modularidad.

#### Louvain

Alterna movimientos locales de vértices y agregación de comunidades.

#### Leiden

Refina el enfoque de Louvain y busca comunidades mejor conectadas internamente.

Cada método puede producir resultados diferentes.

---

### 3.10.39. Girvan-Newman

Proceso conceptual:

1. calcular intermediación de aristas;
2. eliminar la arista con mayor puntuación;
3. recalcular las intermediaciones;
4. repetir;
5. observar cómo el grafo se divide.

Las aristas entre comunidades suelen concentrar muchos caminos mínimos.

Ventajas:

- interpretación visual clara;
- produce una jerarquía de divisiones;
- conecta centralidad y comunidades.

Limitaciones:

- recalcular intermediaciones es costoso;
- puede ser lento en grafos grandes.

---

### 3.10.40. Propagación de etiquetas

Inicialmente, cada vértice puede tener una etiqueta.

En cada iteración adopta una etiqueta dominante entre sus vecinos.

Los grupos emergen cuando muchas etiquetas se estabilizan.

Ventajas:

- rápida;
- simple;
- escalable.

Limitaciones:

- puede ser no determinista;
- distintas ejecuciones pueden producir resultados diferentes;
- puede converger a una comunidad demasiado grande;
- el orden de actualización puede influir.

Para reproducibilidad conviene fijar una semilla cuando la implementación lo permita.

---

### 3.10.41. Optimización voraz de modularidad

Un método voraz comienza con una comunidad por vértice.

Después fusiona comunidades cuando la unión aumenta la modularidad.

Proceso:

```text
comunidades individuales
        ↓
fusiones beneficiosas
        ↓
partición final
```

Ventajas:

- interpretación sencilla;
- resultado determinista en muchas implementaciones;
- adecuado para ejemplos educativos.

Limitaciones:

- una decisión local puede impedir una solución global mejor;
- depende de los desempates;
- hereda las limitaciones de la modularidad.

---

### 3.10.42. Louvain y Leiden

#### Louvain

Alterna dos fases:

1. mover vértices a comunidades vecinas para mejorar modularidad;
2. contraer cada comunidad en un supervértice.

El proceso se repite a varias escalas.

#### Leiden

Introduce refinamientos para evitar comunidades internamente mal conectadas y mejorar la calidad de la partición.

Estos métodos son útiles en redes grandes.

Sus resultados pueden depender de:

- semilla;
- orden de actualización;
- parámetro de resolución;
- pesos;
- implementación.

---

### 3.10.43. Parámetro de resolución y límite de resolución

La escala de las comunidades puede controlarse mediante un parámetro de resolución en algunos métodos.

```text
resolución baja
→ grupos más grandes

resolución alta
→ grupos más pequeños
```

La modularidad clásica puede no detectar comunidades pequeñas dentro de redes grandes.

Este fenómeno se conoce como:

```text
límite de resolución
```

Por ello conviene analizar varias escalas y no asumir que una única partición es definitiva.

---

### 3.10.44. Aplicaciones en robótica

#### Mapas topológicos

Detectar regiones densamente conectadas:

- habitaciones;
- pasillos;
- plantas;
- edificios;
- zonas funcionales.

#### Lugares importantes

La centralidad puede ayudar a localizar:

- intersecciones;
- zonas de paso;
- puntos de recarga;
- estaciones;
- lugares convenientes para guardar recursos.

#### Comunicación multi-robot

Analizar:

- robots con muchos enlaces;
- robots puente entre subredes;
- nodos adecuados como coordinadores;
- vulnerabilidad de la red.

#### Grafos semánticos

Identificar:

- conceptos centrales;
- objetos relacionados;
- categorías;
- grupos temáticos;
- relaciones entre habitaciones y funciones.

#### Planificación

Priorizar nodos que:

- reducen distancias;
- conectan regiones;
- ofrecen rutas alternativas;
- concentran tráfico.

---

### 3.10.45. Lugares importantes en mapas topológicos

En un mapa topológico, distintas métricas responden a distintas preguntas.

| Métrica | Interpretación posible |
|---|---|
| Grado | Lugar con muchas conexiones directas |
| Cercanía | Lugar próximo al resto del mapa |
| Intermediación | Lugar que conecta muchas rutas |
| Autovector | Lugar conectado con zonas importantes |
| PageRank | Lugar al que conducen transiciones relevantes |
| Comunidad | Región funcional o espacial |

Ejemplo:

```text
hall central
```

puede dominar por grado y cercanía.

```text
puerta entre dos edificios
```

puede dominar por intermediación.

```text
zona principal de una planta
```

puede dominar por autovector o PageRank.

---

### 3.10.46. Centralidad en redes de comunicación multi-robot

Supongamos una red:

```text
R1 — R2 — R3
      │
      R4 — R5
```

`R2` puede tener alto grado.

`R2` y `R4` pueden tener alta intermediación.

Si `R4` es el único enlace hacia `R5`, su fallo puede aislar parte de la red.

Las métricas pueden utilizarse para:

- seleccionar coordinadores;
- distribuir información;
- detectar puntos únicos de fallo;
- colocar repetidores;
- planificar redundancia;
- priorizar enlaces.

Una puntuación alta también puede indicar riesgo de sobrecarga.

---

### 3.10.47. Relación con grafos semánticos

En un grafo semántico:

```text
vértices
→ objetos, lugares, conceptos o acciones

aristas
→ relaciones semánticas
```

La centralidad puede identificar conceptos muy relacionados.

PageRank puede destacar conceptos referenciados desde otros conceptos relevantes.

Las comunidades pueden formar temas:

```text
navegación
percepción
manipulación
seguridad
```

Sin embargo, una comunidad matemática no siempre coincide con una categoría semántica diseñada por una persona.

Debe validarse con conocimiento del dominio.

---

### 3.10.48. Código del apartado

El código completo del ejemplo se encuentra en:

- [Ver `10_centralidad_pagerank_comunidades.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/03_algoritmos/10_centralidad_pagerank_comunidades.py)

El script está guardado en:

```text
Grafos/03_algoritmos/10_centralidad_pagerank_comunidades.py
```

Este archivo se encarga de:

1. crear un grafo no dirigido con tres grupos densamente conectados;
2. añadir dos conexiones entre grupos;
3. calcular la centralidad de grado;
4. calcular la centralidad de cercanía;
5. calcular la cercanía armónica;
6. implementar la intermediación mediante el algoritmo de Brandes;
7. calcular la centralidad de autovector mediante el método de potencias;
8. crear una versión dirigida y ponderada para PageRank;
9. incluir un vértice colgante;
10. calcular PageRank iterativamente;
11. detectar comunidades mediante una optimización voraz de modularidad;
12. calcular la modularidad de la partición;
13. calcular la intermediación de las aristas;
14. ordenar los vértices según cada métrica;
15. comparar los resultados con NetworkX;
16. verificar que PageRank suma uno;
17. verificar que se recuperan las tres comunidades previstas.

En este apartado solo se hace referencia al script que crea los grafos y calcula las métricas. No se incluye ni se referencia el archivo encargado de representar la animación.

Las constantes principales son:

```python
DAMPING_FACTOR = 0.85
PAGERANK_TOLERANCE = 1e-10
EIGENVECTOR_TOLERANCE = 1e-10
TARGET_COMMUNITIES = 3
```

---

#### Construcción de la red estructural

La función `obtener_aristas_red_estructural()` crea tres grupos completos de cinco vértices:

```python
def obtener_aristas_red_estructural():
    """
    Devuelve una red no dirigida con tres grupos densos.

    Cada grupo contiene cinco vértices y forma un K5. Los enlaces E—F y
    J—K conectan las comunidades y hacen que algunos vértices actúen como
    puentes estructurales.
    """

    community_1 = list("ABCDE")
    community_2 = list("FGHIJ")
    community_3 = list("KLMNO")

    edges = []
    for community in (community_1, community_2, community_3):
        edges.extend(combinations(community, 2))

    edges.extend([
        ("E", "F"),
        ("J", "K"),
    ])

    return list(edges)
```

Los grupos son:

```text
C1 = {A, B, C, D, E}
C2 = {F, G, H, I, J}
C3 = {K, L, M, N, O}
```

Cada grupo forma un grafo completo `K5`.

Un `K5` contiene:

```text
5 · 4 / 2 = 10 aristas
```

Por tanto, los tres grupos aportan:

```text
3 · 10 = 30 aristas internas
```

Después se añaden dos conexiones entre comunidades:

```text
E — F
J — K
```

El grafo completo contiene:

```text
15 vértices
32 aristas
```

Las dos aristas externas permiten estudiar nodos puente y conexiones con alta intermediación.

---

#### Creación del grafo base

La función `crear_grafo_estructural()` construye el grafo no dirigido:

```python
def crear_grafo_estructural():
    """Crea el grafo base usado por centralidades y comunidades."""

    graph = nx.Graph()
    graph.add_nodes_from(list("ABCDEFGHIJKLMNO"))
    graph.add_edges_from(obtener_aristas_red_estructural())

    graph.graph["expected_communities"] = [
        frozenset("ABCDE"),
        frozenset("FGHIJ"),
        frozenset("KLMNO"),
    ]
    graph.graph["bridge_edges"] = [
        ("E", "F"),
        ("J", "K"),
    ]

    return graph
```

Se utiliza:

```python
nx.Graph()
```

porque las primeras métricas y la detección de comunidades se aplican sobre una red estructural no dirigida.

El grafo guarda dos datos auxiliares:

```text
expected_communities
→ partición que se espera recuperar

bridge_edges
→ aristas que enlazan comunidades distintas
```

Las aristas puente registradas son:

```text
E — F
J — K
```

---

#### Validación del grafo estructural

La función `validar_grafo_estructural()` comprueba las condiciones básicas:

```python
def validar_grafo_estructural(graph):
    """Comprueba las propiedades básicas del ejemplo."""

    if graph.is_directed():
        raise ValueError("El grafo base debe ser no dirigido.")
    if graph.number_of_nodes() == 0:
        raise ValueError("El grafo no puede estar vacío.")
    if not nx.is_connected(graph):
        raise ValueError("El ejemplo debe ser conexo.")
    if nx.number_of_selfloops(graph) != 0:
        raise ValueError("El ejemplo no debe contener bucles propios.")
```

Se verifica que:

- el grafo sea no dirigido;
- exista al menos un vértice;
- toda la red sea conexa;
- no existan bucles propios.

La red es una sola componente conectada, pero contiene tres comunidades internas.

Esto permite distinguir:

```text
componente conectada
→ grupo completamente separado del resto

comunidad
→ grupo denso que puede conservar enlaces externos
```

---

#### Ordenación de las puntuaciones

La función `ordenar_puntuaciones()` genera los rankings:

```python
def ordenar_puntuaciones(scores):
    """Ordena de mayor a menor y usa el nombre como desempate."""

    return sorted(
        scores.items(),
        key=lambda item: (-item[1], str(item[0])),
    )
```

La ordenación utiliza:

```text
primero
→ puntuación descendente

después
→ identificador ascendente
```

El segundo criterio resuelve los empates de forma determinista.

---

#### Centralidad de grado

La función `calcular_centralidad_grado()` implementa:

```text
C_D(v) = deg(v) / (n - 1)
```

```python
def calcular_centralidad_grado(graph):
    """Calcula grado normalizado: deg(v)/(n-1)."""

    n = graph.number_of_nodes()
    denominator = max(n - 1, 1)
    return {
        node: graph.degree(node) / denominator
        for node in graph.nodes()
    }
```

En el ejemplo:

```text
n = 15
n - 1 = 14
```

Los vértices internos de un `K5` tienen grado cuatro:

```text
4 / 14 = 0,28571429
```

Los vértices `E`, `F`, `J` y `K` también tienen una conexión entre comunidades, por lo que alcanzan grado cinco:

```text
5 / 14 = 0,35714286
```

El ranking comienza con:

```text
E = 0,35714286
F = 0,35714286
J = 0,35714286
K = 0,35714286
```

El desempate alfabético coloca a `E` en la primera posición.

---

#### Centralidad de cercanía

La función `calcular_centralidad_cercania()` calcula la proximidad de cada nodo al resto:

```python
def calcular_centralidad_cercania(graph):
    """
    Calcula cercanía con la corrección habitual para desconexión.

    En este ejemplo el grafo es conexo, pero la fórmula también funciona
    por componentes.
    """

    n = graph.number_of_nodes()
    closeness = {}

    for source in graph.nodes():
        distances = dict(nx.single_source_shortest_path_length(graph, source))
        reachable = len(distances)
        total_distance = sum(distances.values())

        if total_distance == 0 or n <= 1:
            closeness[source] = 0.0
            continue

        local = (reachable - 1) / total_distance
        correction = (reachable - 1) / (n - 1)
        closeness[source] = local * correction

    return closeness
```

La fórmula local es:

```text
vértices alcanzables - 1
────────────────────────
suma de distancias
```

Después se aplica una corrección por el tamaño de la componente alcanzable.

Aunque el ejemplo es conexo, la implementación también puede trabajar con componentes separadas.

Los mayores valores son:

```text
F = 0,51851852
J = 0,51851852
```

`F` y `J` se encuentran en la comunidad central y reducen la distancia media hacia los grupos situados a ambos lados.

---

#### Cercanía armónica

La función `calcular_cercania_armonica()` suma los inversos de las distancias:

```python
def calcular_cercania_armonica(graph):
    """Calcula cercanía armónica normalizada."""

    n = graph.number_of_nodes()
    denominator = max(n - 1, 1)
    harmonic = {}

    for source in graph.nodes():
        distances = nx.single_source_shortest_path_length(graph, source)
        harmonic[source] = sum(
            1.0 / distance
            for node, distance in distances.items()
            if node != source and distance > 0
        ) / denominator

    return harmonic
```

La expresión utilizada es:

```text
H(v) =
1
───── · Σ 1 / d(v, u)
n - 1
```

Los vértices inalcanzables aportarían cero.

En el grafo conexo del ejemplo, los primeros valores son:

```text
F = 0,63095238
J = 0,63095238
E = 0,59523810
K = 0,59523810
```

---

#### Centralidad de intermediación mediante Brandes

La función `calcular_intermediacion_brandes()` implementa el algoritmo de Brandes para un grafo no ponderado:

```python
def calcular_intermediacion_brandes(graph):
    """Implementa Brandes para un grafo no ponderado y no dirigido."""

    nodes = list(graph.nodes())
    centrality = dict.fromkeys(nodes, 0.0)

    for source in nodes:
        stack = []
        predecessors = {node: [] for node in nodes}
        sigma = dict.fromkeys(nodes, 0.0)
        sigma[source] = 1.0
        distance = dict.fromkeys(nodes, -1)
        distance[source] = 0
        queue = deque([source])

        while queue:
            vertex = queue.popleft()
            stack.append(vertex)

            for neighbor in sorted(graph.neighbors(vertex)):
                if distance[neighbor] < 0:
                    queue.append(neighbor)
                    distance[neighbor] = distance[vertex] + 1

                if distance[neighbor] == distance[vertex] + 1:
                    sigma[neighbor] += sigma[vertex]
                    predecessors[neighbor].append(vertex)

        dependency = dict.fromkeys(nodes, 0.0)

        while stack:
            vertex = stack.pop()
            for predecessor in predecessors[vertex]:
                if sigma[vertex] > 0:
                    dependency[predecessor] += (
                        sigma[predecessor] / sigma[vertex]
                    ) * (1.0 + dependency[vertex])

            if vertex != source:
                centrality[vertex] += dependency[vertex]

    for node in centrality:
        centrality[node] /= 2.0

    n = len(nodes)
    if n > 2:
        normalization = 2.0 / ((n - 1) * (n - 2))
        for node in centrality:
            centrality[node] *= normalization

    return centrality
```

Para cada origen se calculan:

```text
distance
→ distancia mínima

sigma
→ número de caminos mínimos

predecessors
→ predecesores de los caminos mínimos

dependency
→ dependencia acumulada
```

La primera fase ejecuta una BFS desde cada origen.

La segunda recorre la pila en orden inverso y distribuye las dependencias.

Como el grafo es no dirigido, cada par se cuenta dos veces y se corrige mediante:

```python
centrality[node] /= 2.0
```

Después se aplica la normalización:

```text
2 / ((n - 1)(n - 2))
```

Los valores más altos son:

```text
F = 0,49450549
J = 0,49450549
E = 0,43956044
K = 0,43956044
```

`F` y `J` dominan porque muchos caminos mínimos entre la primera y la tercera comunidad atraviesan la comunidad central.

---

#### Centralidad de autovector

La función `calcular_autovector_iterativo()` utiliza el método de potencias:

```python
def calcular_autovector_iterativo(
    graph,
    tolerance=EIGENVECTOR_TOLERANCE,
    max_iterations=500,
):
    """Calcula centralidad de autovector mediante el método de potencias."""

    nodes = sorted(graph.nodes())
    initial = 1.0 / sqrt(len(nodes))
    scores = {node: initial for node in nodes}
    trace = [(0, dict(scores), float("inf"))]

    for iteration in range(1, max_iterations + 1):
        new_scores = {
            node: sum(scores[neighbor] for neighbor in graph.neighbors(node))
            for node in nodes
        }
        norm = sqrt(sum(value * value for value in new_scores.values()))
        if norm == 0:
            raise ValueError("No puede normalizarse el autovector.")

        new_scores = {
            node: value / norm
            for node, value in new_scores.items()
        }
        delta = max(
            abs(new_scores[node] - scores[node])
            for node in nodes
        )
        scores = new_scores
        trace.append((iteration, dict(scores), delta))

        if delta < tolerance:
            break
    else:
        raise RuntimeError("La centralidad de autovector no convergió.")

    return scores, trace
```

La puntuación inicial es uniforme en norma euclídea:

```text
1 / √n
```

En cada iteración:

1. cada vértice suma las puntuaciones de sus vecinos;
2. se calcula la norma del nuevo vector;
3. se normaliza;
4. se obtiene el cambio máximo;
5. se comprueba la tolerancia.

El criterio de parada es:

```text
delta < 10⁻¹⁰
```

Los mayores valores son:

```text
F = 0,35506274
J = 0,35506274
G = 0,30473330
H = 0,30473330
I = 0,30473330
```

La importancia se concentra en la comunidad central porque conecta las otras dos regiones.

---

#### Grafo dirigido para PageRank

PageRank no se calcula sobre el grafo no dirigido original.

La función `crear_grafo_dirigido_pagerank()` construye una versión dirigida y ponderada:

```python
def crear_grafo_dirigido_pagerank(graph):
    """
    Crea una versión dirigida y ponderada para PageRank.

    Cada arista base se añade en ambos sentidos. Después se refuerzan
    enlaces entrantes hacia E, H y L. El vértice O queda sin salidas para
    mostrar el tratamiento de vértices colgantes.
    """

    directed = nx.DiGraph()
    directed.add_nodes_from(graph.nodes())

    for origin, destination in graph.edges():
        directed.add_edge(origin, destination, weight=1.0)
        directed.add_edge(destination, origin, weight=1.0)

    for target, boosted_weight in (("E", 1.8), ("H", 3.0), ("L", 2.2)):
        for origin in graph.neighbors(target):
            if directed.has_edge(origin, target):
                directed[origin][target]["weight"] = boosted_weight

    for destination in list(directed.successors("O")):
        directed.remove_edge("O", destination)

    return directed
```

Cada arista no dirigida se convierte inicialmente en dos aristas:

```text
u → v
v → u
```

con peso:

```text
1,0
```

Después se refuerzan las conexiones entrantes hacia:

```text
E → peso 1,8
H → peso 3,0
L → peso 2,2
```

Finalmente se eliminan todas las salidas de `O`.

Por tanto:

```text
O es un vértice colgante
```

El vértice sigue recibiendo enlaces, pero no reparte directamente su puntuación mediante aristas salientes.

---

#### PageRank iterativo

La función `ejecutar_pagerank_iterativo()` implementa PageRank ponderado:

```python
def ejecutar_pagerank_iterativo(
    graph,
    damping=DAMPING_FACTOR,
    tolerance=PAGERANK_TOLERANCE,
    max_iterations=500,
):
    """Calcula PageRank ponderado, incluyendo la masa de nodos colgantes."""

    if not graph.is_directed():
        raise ValueError("PageRank se ejecuta sobre el grafo dirigido.")

    nodes = sorted(graph.nodes())
    n = len(nodes)
    scores = {node: 1.0 / n for node in nodes}
    trace = [(0, dict(scores), float("inf"))]

    out_weight = {
        node: sum(
            float(data.get("weight", 1.0))
            for _, _, data in graph.out_edges(node, data=True)
        )
        for node in nodes
    }

    for iteration in range(1, max_iterations + 1):
        dangling_mass = sum(
            scores[node]
            for node in nodes
            if out_weight[node] == 0
        )

        new_scores = {}
        for node in nodes:
            incoming = 0.0
            for predecessor, _, data in graph.in_edges(node, data=True):
                if out_weight[predecessor] > 0:
                    incoming += (
                        scores[predecessor]
                        * float(data.get("weight", 1.0))
                        / out_weight[predecessor]
                    )

            new_scores[node] = (
                (1.0 - damping) / n
                + damping * dangling_mass / n
                + damping * incoming
            )

        total = sum(new_scores.values())
        new_scores = {
            node: value / total
            for node, value in new_scores.items()
        }
        delta = sum(
            abs(new_scores[node] - scores[node])
            for node in nodes
        )
        scores = new_scores
        trace.append((iteration, dict(scores), delta))

        if delta < tolerance:
            break
    else:
        raise RuntimeError("PageRank no convergió.")

    return scores, trace
```

La inicialización es uniforme:

```text
PR₀(v) = 1 / n
```

Para cada vértice se calcula el peso total saliente:

```text
out_weight(v)
```

En cada iteración también se calcula la masa de los vértices colgantes:

```text
dangling_mass
```

La actualización contiene tres términos:

```text
salto aleatorio
+
masa redistribuida de nodos colgantes
+
importancia recibida por aristas entrantes
```

La fórmula implementada es:

```text
PR(v) =
(1 - d) / n
+
d · masa_colgante / n
+
d · importancia_entrante
```

con:

```text
d = 0,85
```

Después de cada iteración se normaliza para mantener:

```text
Σ PR(v) = 1
```

El cambio utilizado para detener el cálculo es la distancia `L1`:

```text
Σ |PR_nuevo(v) - PR_anterior(v)|
```

Los cinco primeros vértices son:

```text
H = 0,12191513
E = 0,11593753
F = 0,08515190
J = 0,07186620
A = 0,06821163
```

`H` obtiene la mayor puntuación porque recibe enlaces reforzados con peso `3,0`.

---

#### Normalización de particiones

La función `normalizar_particion()` permite comparar comunidades independientemente del orden:

```python
def normalizar_particion(communities):
    """Convierte una partición en un conjunto comparable de frozenset."""

    return frozenset(frozenset(community) for community in communities)
```

Cada comunidad se convierte en un `frozenset`, y la partición completa también se convierte en un conjunto inmutable.

Por tanto:

```text
{A, B, C}
```

y:

```text
{C, A, B}
```

se consideran la misma comunidad.

---

#### Detección voraz de comunidades

La función `detectar_comunidades_voraz()` comienza con una comunidad por vértice:

```python
def detectar_comunidades_voraz(
    graph,
    target_communities=TARGET_COMMUNITIES,
):
    """
    Fusiona comunidades eligiendo en cada paso la partición de mayor Q.

    Se detiene al alcanzar el número objetivo de comunidades. El ejemplo
    se ha construido con tres grupos densos, por lo que el objetivo es 3.
    """

    communities = [frozenset([node]) for node in sorted(graph.nodes())]
    initial_modularity = nx.community.modularity(graph, communities)
    trace = [
        {
            "communities": list(communities),
            "modularity": initial_modularity,
            "merged": None,
        }
    ]

    while len(communities) > target_communities:
        best = None

        for first_index, second_index in combinations(range(len(communities)), 2):
            first = communities[first_index]
            second = communities[second_index]

            if not any(
                graph.has_edge(origin, destination)
                for origin in first
                for destination in second
            ):
                continue

            merged = first | second
            candidate = [
                community
                for index, community in enumerate(communities)
                if index not in {first_index, second_index}
            ] + [merged]
            candidate = sorted(candidate, key=lambda group: tuple(sorted(group)))
            modularity = nx.community.modularity(graph, candidate)
            tie_key = (
                tuple(sorted(first)),
                tuple(sorted(second)),
            )

            if (
                best is None
                or modularity > best[0] + 1e-15
                or (
                    abs(modularity - best[0]) <= 1e-15
                    and tie_key < best[1]
                )
            ):
                best = (
                    modularity,
                    tie_key,
                    candidate,
                    (first, second),
                )

        if best is None:
            raise RuntimeError("No se encontró una fusión válida.")

        modularity, _, communities, merged_pair = best
        trace.append(
            {
                "communities": list(communities),
                "modularity": modularity,
                "merged": merged_pair,
            }
        )

    return communities, trace
```

En cada paso:

1. se examinan pares de comunidades;
2. solo se consideran pares conectados por alguna arista;
3. se fusiona temporalmente el par;
4. se calcula la modularidad;
5. se conserva la fusión con mayor valor;
6. se resuelven empates de forma determinista;
7. se repite hasta obtener tres comunidades.

El algoritmo parte de:

```text
15 comunidades
```

y realiza:

```text
12 fusiones
```

hasta alcanzar:

```text
3 comunidades
```

La partición final es:

```text
C1 = {A, B, C, D, E}
C2 = {F, G, H, I, J}
C3 = {K, L, M, N, O}
```

La modularidad obtenida es:

```text
Q = 0,60400391
```

---

#### Etiquetas canónicas de comunidad

La función `calcular_mapa_comunidades()` asigna números estables:

```python
def calcular_mapa_comunidades(communities):
    """Asigna una etiqueta canónica C1, C2, ... a cada vértice."""

    ordered = sorted(communities, key=lambda group: tuple(sorted(group)))
    return {
        node: index + 1
        for index, community in enumerate(ordered)
        for node in community
    }
```

El resultado es:

```text
A, B, C, D, E → C1
F, G, H, I, J → C2
K, L, M, N, O → C3
```

La etiqueta depende del orden alfabético de los grupos y no de una identidad interna cambiante.

---

#### Comprobación de PageRank sin depender de SciPy

La función `calcular_pagerank_referencia_networkx_sin_scipy()` utiliza la implementación iterativa pura incluida en NetworkX:

```python
def calcular_pagerank_referencia_networkx_sin_scipy(graph):
    """
    Calcula PageRank con la implementación iterativa pura de NetworkX.

    ``nx.pagerank`` delega en algunas versiones de NetworkX en una
    implementación basada en SciPy. En entornos donde SciPy está incompleto,
    mal instalado o sombreado por otro módulo, esa llamada puede fallar antes
    de comenzar el cálculo con un error similar a::

        AttributeError: module 'scipy' has no attribute 'sparse'

    Para que este ejemplo educativo no dependa de ``scipy.sparse``, se usa
    directamente la implementación de iteración de potencias escrita en
    Python que NetworkX incluye en el mismo módulo de PageRank.
    """

    try:
        from networkx.algorithms.link_analysis.pagerank_alg import (
            _pagerank_python,
        )
    except ImportError as error:
        raise RuntimeError(
            "La versión instalada de NetworkX no contiene la implementación "
            "iterativa pura de PageRank. Actualiza NetworkX o repara SciPy."
        ) from error

    return _pagerank_python(
        graph,
        alpha=DAMPING_FACTOR,
        max_iter=1000,
        tol=1e-12,
        weight="weight",
    )
```

Esta función evita que la comprobación dependa de:

```text
scipy.sparse
```

La implementación propia de PageRank sigue siendo la función:

```text
ejecutar_pagerank_iterativo()
```

La función de referencia solo se utiliza para verificar que el resultado coincide con NetworkX.

---

#### Comparación con NetworkX

La función `comprobar_con_networkx()` compara todas las métricas:

```python
def comprobar_con_networkx(graph, directed_graph, results):
    """Compara todas las métricas con implementaciones de referencia."""

    nx_degree = nx.degree_centrality(graph)
    nx_closeness = nx.closeness_centrality(graph)
    nx_betweenness = nx.betweenness_centrality(graph, normalized=True)
    nx_eigenvector = nx.eigenvector_centrality(graph, max_iter=1000, tol=1e-12)
    nx_pagerank = calcular_pagerank_referencia_networkx_sin_scipy(
        directed_graph
    )
    nx_communities = nx.community.greedy_modularity_communities(
        graph,
        cutoff=TARGET_COMMUNITIES,
        best_n=TARGET_COMMUNITIES,
    )

    def close_dict(first, second, tolerance=1e-7):
        return all(
            abs(first[node] - second[node]) <= tolerance
            for node in first
        )

    expected = normalizar_particion(graph.graph["expected_communities"])
    obtained = normalizar_particion(results["communities"])
    networkx_partition = normalizar_particion(nx_communities)

    return {
        "degree_matches": close_dict(results["degree"], nx_degree),
        "closeness_matches": close_dict(results["closeness"], nx_closeness),
        "betweenness_matches": close_dict(results["betweenness"], nx_betweenness),
        "eigenvector_matches": close_dict(results["eigenvector"], nx_eigenvector, 1e-6),
        "pagerank_matches": close_dict(results["pagerank"], nx_pagerank, 1e-7),
        "pagerank_sums_to_one": abs(sum(results["pagerank"].values()) - 1.0) <= 1e-10,
        "expected_communities_match": obtained == expected,
        "networkx_communities_match": obtained == networkx_partition,
        "modularity_matches": abs(
            results["modularity"]
            - nx.community.modularity(graph, nx_communities)
        ) <= 1e-12,
    }
```

Las comprobaciones son:

```text
degree_matches
closeness_matches
betweenness_matches
eigenvector_matches
pagerank_matches
pagerank_sums_to_one
expected_communities_match
networkx_communities_match
modularity_matches
```

Todas deben devolver:

```text
True
```

La comparación de comunidades se realiza contra:

```python
nx.community.greedy_modularity_communities(...)
```

La modularidad también se compara con la calculada directamente por NetworkX.

---

#### Cálculo conjunto de los resultados

La función `calcular_resultados()` ejecuta el análisis completo:

```python
def calcular_resultados(graph):
    """Ejecuta todas las métricas y la detección de comunidades."""

    validar_grafo_estructural(graph)
    directed_graph = crear_grafo_dirigido_pagerank(graph)

    degree = calcular_centralidad_grado(graph)
    closeness = calcular_centralidad_cercania(graph)
    harmonic = calcular_cercania_armonica(graph)
    betweenness = calcular_intermediacion_brandes(graph)
    eigenvector, eigenvector_trace = calcular_autovector_iterativo(graph)
    pagerank, pagerank_trace = ejecutar_pagerank_iterativo(directed_graph)
    communities, community_trace = detectar_comunidades_voraz(graph)
    modularity = nx.community.modularity(graph, communities)
    edge_betweenness = nx.edge_betweenness_centrality(graph, normalized=True)

    results = {
        "degree": degree,
        "closeness": closeness,
        "harmonic": harmonic,
        "betweenness": betweenness,
        "eigenvector": eigenvector,
        "eigenvector_trace": eigenvector_trace,
        "pagerank": pagerank,
        "pagerank_trace": pagerank_trace,
        "communities": communities,
        "community_trace": community_trace,
        "modularity": modularity,
        "edge_betweenness": edge_betweenness,
        "directed_graph": directed_graph,
    }
    results["states"] = crear_estados_animacion(graph, results)
    return results
```

El diccionario final contiene:

| Campo | Resultado |
|---|---|
| `degree` | Centralidad de grado |
| `closeness` | Centralidad de cercanía |
| `harmonic` | Cercanía armónica |
| `betweenness` | Intermediación de vértices |
| `eigenvector` | Centralidad de autovector |
| `eigenvector_trace` | Evolución del método de potencias |
| `pagerank` | PageRank final |
| `pagerank_trace` | Evolución iterativa de PageRank |
| `communities` | Comunidades finales |
| `community_trace` | Fusiones realizadas |
| `modularity` | Modularidad final |
| `edge_betweenness` | Intermediación de aristas |
| `directed_graph` | Grafo dirigido utilizado por PageRank |

---

#### Resultados principales

Los ganadores de cada métrica son:

| Métrica | Vértice | Valor |
|---|---|---:|
| Grado | E | 0,35714286 |
| Cercanía | F | 0,51851852 |
| Cercanía armónica | F | 0,63095238 |
| Intermediación | F | 0,49450549 |
| Autovector | F | 0,35506274 |
| PageRank | H | 0,12191513 |

Existen empates relevantes:

```text
Grado
→ E, F, J y K

Cercanía
→ F y J

Cercanía armónica
→ F y J

Intermediación
→ F y J

Autovector
→ F y J
```

El orden alfabético se utiliza únicamente para ordenar esos empates.

Las aristas con mayor intermediación son:

```text
E — F = 0,47619048
J — K = 0,47619048
F — J = 0,34285714
```

Las dos primeras son precisamente las conexiones entre comunidades.

> **Idea clave:**  
> Las métricas no responden a la misma pregunta. `E` destaca por conexiones directas, `F` por su posición global y `H` por la importancia dirigida que recibe en PageRank. Los colores de comunidad describen grupos, no una puntuación de centralidad.

---

### 3.10.49. Resultado visual

La imagen final generada por el script se encuentra en:

- [Ver `10_centralidad_pagerank_comunidades.png` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/03_algoritmos/10_centralidad_pagerank_comunidades.png)

![Comparación final de centralidad, PageRank y comunidades](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/03_algoritmos/10_centralidad_pagerank_comunidades.png)

La imagen reúne los resultados finales en tres zonas.

#### Tabla de métricas

El panel izquierdo presenta para cada vértice:

```text
grado
cercanía
intermediación
autovector
PageRank
comunidad
```

Esto permite comprobar que un mismo vértice puede ocupar posiciones diferentes según la métrica utilizada.

#### Grafo estructural

En el panel principal:

```text
tamaño del vértice
→ PageRank

color
→ comunidad

arista roja
→ enlace entre comunidades
```

Las tres comunidades son:

```text
C1 = {A, B, C, D, E}
C2 = {F, G, H, I, J}
C3 = {K, L, M, N, O}
```

Las conexiones rojas:

```text
E — F
J — K
```

unen los tres grupos.

`H` es el vértice de mayor tamaño porque obtiene el PageRank más alto.

#### Comparación de ganadores

El panel inferior resume:

```text
Grado         → E
Cercanía      → F
Intermediación→ F
Autovector    → F
PageRank      → H
```

También se muestra:

```text
Comunidades = 3
Modularidad = 0,6040
```

> **Interpretación:**  
> La figura permite distinguir tres conceptos simultáneos: la puntuación numérica de cada métrica, la importancia dirigida representada por PageRank y la pertenencia estructural a una comunidad.

---

### 3.10.50. Vídeo o demostración visual

[10_centralidad_pagerank_comunidades.webm](https://github.com/user-attachments/assets/6530ab9a-95ca-4b53-9b74-ed2dc95aad75)

El vídeo muestra la animación completa desde la red estructural inicial hasta la comparación final.

La secuencia recorre:

```text
centralidad de grado
        ↓
centralidad de cercanía
        ↓
centralidad de intermediación
        ↓
centralidad de autovector
        ↓
PageRank
        ↓
detección de comunidades
        ↓
comparación final
```

Durante la animación se observa:

1. la creación de los tres grupos densos;
2. la incorporación de las aristas `E—F` y `J—K`;
3. el cálculo del grado de todos los vértices;
4. el ranking de los cinco primeros por grado;
5. el cálculo de distancias para cercanía;
6. la aparición de `F` y `J` como vértices centrales;
7. el cálculo de intermediación mediante caminos mínimos;
8. la importancia de los nodos puente;
9. la propagación iterativa de la centralidad de autovector;
10. la normalización en cada paso;
11. la convergencia del método de potencias;
12. la transformación a un grafo dirigido;
13. el refuerzo de enlaces entrantes hacia `E`, `H` y `L`;
14. la aparición de `O` como vértice colgante;
15. la inicialización uniforme de PageRank;
16. la redistribución de la masa colgante;
17. la transferencia ponderada de importancia;
18. la disminución progresiva del cambio `L1`;
19. la convergencia de PageRank;
20. el comienzo con una comunidad por vértice;
21. las fusiones voraces;
22. la evolución de la modularidad;
23. la obtención de tres comunidades;
24. la comparación final de las métricas.

En las fases de centralidad:

```text
tamaño del vértice
→ puntuación de la métrica actual

tono del vértice
→ magnitud relativa

vértice destacado
→ posición actual del ranking
```

Durante la fase de PageRank:

```text
flechas
→ enlaces dirigidos

grosor
→ peso del enlace

tamaño
→ PageRank actual

delta
→ cambio entre iteraciones
```

La animación permite observar que PageRank comienza con:

```text
PR₀(v) = 1/15
```

y termina con:

```text
H = 0,12191513
```

Durante la detección de comunidades:

```text
color
→ comunidad actual

resaltado
→ grupos que se fusionan

Q
→ modularidad de la partición
```

El proceso comienza con:

```text
15 comunidades
```

y termina con:

```text
3 comunidades
Q = 0,60400391
```

La comparación final muestra que:

```text
E
→ mayor grado según el desempate

F
→ mayor cercanía, intermediación y autovector

H
→ mayor PageRank
```

> **Idea visual principal:**  
> El tamaño de un nodo y su color representan conceptos distintos. El tamaño expresa una puntuación de importancia, mientras que el color expresa la comunidad a la que pertenece.

---

### 3.10.51. Comparación de métricas

| Métrica | Pregunta principal | Información utilizada |
|---|---|---|
| Grado | ¿Cuántos vecinos tiene? | Vecindad inmediata |
| Cercanía | ¿Qué tan cerca está del resto? | Caminos mínimos |
| Intermediación | ¿Cuántas rutas dependen de él? | Caminos mínimos entre pares |
| Autovector | ¿Está conectado con nodos importantes? | Estructura espectral |
| PageRank | ¿Recibe importancia mediante enlaces? | Paseo aleatorio dirigido |
| Comunidad | ¿Con qué grupo está más relacionado? | Densidad o estructura interna |

No debe elegirse una métrica solo porque produzca un ranking claro.

Debe elegirse porque representa la pregunta del problema.

---

### 3.10.52. Correlación y desacuerdo entre métricas

En algunas redes, varias métricas producen rankings parecidos.

Ejemplo:

```text
un gran centro conectado con casi todos
```

puede dominar por grado, cercanía, autovector y PageRank.

En otras redes aparecen desacuerdos.

Ejemplo:

```text
un puente estrecho entre dos comunidades
```

puede tener:

```text
grado moderado
PageRank moderado
intermediación muy alta
```

Estos desacuerdos aportan información.

No indican necesariamente un error.

---

### 3.10.53. Normalización de las puntuaciones

Algunas métricas se normalizan para facilitar comparaciones.

Ejemplos:

```text
grado / (n - 1)
intermediación dividida por el máximo posible
PageRank con suma total igual a uno
```

La normalización permite comparar vértices dentro de un mismo grafo.

Comparar puntuaciones entre grafos de tamaños o densidades diferentes requiere más cuidado.

Debe documentarse:

- fórmula utilizada;
- dirección;
- pesos;
- normalización;
- tratamiento de desconexión;
- parámetros.

---

### 3.10.54. Grafos ponderados

Los pesos pueden modificar profundamente las métricas.

#### Grado ponderado

Se suman pesos.

#### Cercanía e intermediación

Los pesos suelen interpretarse como distancias o costes.

#### PageRank

Los pesos pueden representar la proporción de importancia transferida.

#### Comunidades

Los pesos pueden reforzar conexiones internas.

Debe evitarse usar directamente como distancia un peso que represente:

```text
similitud
frecuencia
capacidad
confianza
```

En ocasiones debe transformarse, por ejemplo:

```text
distancia = 1 / similitud
```

siempre justificando la transformación.

---

### 3.10.55. Grafos dirigidos

La dirección cambia la interpretación.

#### Grado

```text
entrada y salida
```

#### Cercanía

```text
alcanzar al resto
o
ser alcanzado desde el resto
```

#### Intermediación

Los caminos deben respetar flechas.

#### Autovector

Puede calcularse con enlaces entrantes o salientes según la convención.

#### PageRank

La importancia fluye normalmente hacia el destino de los enlaces.

#### Comunidades

Pueden utilizarse métodos específicos o una proyección no dirigida.

No debe eliminarse la dirección sin explicar qué información se pierde.

---

### 3.10.56. Redes dinámicas

Una red robótica puede cambiar con el tiempo.

Ejemplos:

- robots que entran o salen del alcance;
- pasillos bloqueados;
- nuevos lugares descubiertos;
- enlaces de comunicación intermitentes;
- cambios semánticos;
- nuevas observaciones.

Recalcular todo desde cero puede ser costoso.

Existen enfoques:

- actualización periódica;
- ventanas temporales;
- métricas incrementales;
- suavizado entre instantes;
- análisis de estabilidad.

Un nodo central en un instante puede dejar de serlo después.

---

### 3.10.57. Robustez y vulnerabilidad

Las centralidades pueden ayudar a estudiar fallos.

Ejemplo:

```text
eliminar el nodo con mayor intermediación
```

puede dividir la red o aumentar mucho las distancias.

También puede analizarse:

- pérdida de conectividad;
- aumento de longitud media;
- fragmentación de comunidades;
- reducción de flujo;
- aislamiento de robots;
- pérdida de redundancia.

Una red robusta no debería depender excesivamente de un único nodo.

---

### 3.10.58. Centralidad no equivale a causalidad

Que un vértice tenga alta centralidad no significa que cause el comportamiento de la red.

La centralidad describe estructura.

Puede existir una variable externa que explique:

- por qué recibe enlaces;
- por qué ocupa una posición central;
- por qué aparece como puente;
- por qué pertenece a una comunidad.

Tampoco implica:

```text
mayor calidad
mayor seguridad
mayor fiabilidad
mayor utilidad en cualquier tarea
```

La interpretación debe acompañarse de conocimiento del sistema.

---

### 3.10.59. Comunidades no equivalen necesariamente a clases reales

Una comunidad detectada es una hipótesis estructural.

Puede no coincidir con:

- habitaciones reales;
- categorías semánticas;
- equipos humanos;
- funciones del sistema;
- zonas físicas.

La partición debe validarse mediante:

- información del dominio;
- etiquetas conocidas;
- estabilidad;
- comparación entre algoritmos;
- análisis de sensibilidad;
- inspección visual.

No debe presentarse automáticamente como una verdad objetiva.

---

### 3.10.60. Errores comunes

| Error | Consecuencia |
|---|---|
| Hablar de “la” centralidad como una única medida | Se ocultan interpretaciones diferentes |
| Elegir la métrica después de ver el resultado | Se favorece una conclusión deseada |
| Confundir grado con importancia global | Se ignora la estructura lejana |
| Confundir grado ponderado con distancia | Se interpreta mal el peso |
| Aplicar cercanía clásica sin revisar desconexión | Aparecen resultados engañosos |
| Ignorar la dirección | Cambia el significado de la red |
| Usar intermediación sin considerar empates de caminos | Se cuentan rutas incorrectamente |
| Suponer que alta intermediación implica alto grado | Puede ser falso |
| Confundir autovector y PageRank | Se atribuye el mismo modelo a métricas distintas |
| No tratar vértices colgantes en PageRank | Se pierde masa de probabilidad |
| No documentar el amortiguamiento | El resultado no es reproducible |
| No fijar tolerancia o iteraciones | Puede no converger como se espera |
| Comparar PageRank de grafos distintos directamente | Las escalas y estructuras difieren |
| Confundir comunidad y componente | Una comunidad puede tener enlaces externos |
| Interpretar colores como verdad semántica | La partición es algorítmica |
| Suponer que la mayor modularidad es la única solución | Puede haber particiones equivalentes |
| Ignorar la semilla de un algoritmo aleatorio | Cambian los resultados |
| Usar una única resolución | Pueden ocultarse grupos pequeños |
| Cambiar el layout entre paneles | Dificulta comparar métricas |
| Escalar tamaños sin límites | Algunos nodos desaparecen o dominan la figura |
| Confundir centralidad con causalidad | Se extraen conclusiones no justificadas |
| Utilizar estas métricas como sustituto de SLAM | No estiman poses ni errores geométricos |

---

### 3.10.61. Relación con componentes conectadas

Union-Find y BFS/DFS responden:

```text
¿Qué vértices están conectados?
```

La detección de comunidades responde:

```text
¿Qué grupos internos aparecen
aunque el grafo siga conectado?
```

Ejemplo:

```text
una sola componente
tres comunidades
```

Union-Find no detecta automáticamente esas tres comunidades, porque todas pertenecen al mismo conjunto conectado.

Se trata de niveles de análisis diferentes.

---

### 3.10.62. Relación con caminos mínimos

La cercanía y la intermediación dependen de caminos mínimos.

#### Cercanía

Utiliza la suma de distancias desde un vértice.

#### Intermediación

Utiliza cuántos caminos mínimos pasan por un vértice o arista.

Por tanto, cambios en:

- pesos;
- dirección;
- conectividad;
- rutas alternativas;

pueden alterar ambas métricas.

Los algoritmos de caminos mínimos proporcionan la base para calcularlas.

---

### 3.10.63. Relación con flujo máximo y cortes

Un nodo o arista con alta intermediación puede parecer un cuello de botella.

Pero intermediación y capacidad no son lo mismo.

```text
intermediación
→ frecuencia en caminos mínimos

flujo máximo
→ cantidad transportable con capacidades
```

Una arista puede tener alta intermediación y gran capacidad.

Otra puede tener intermediación moderada y limitar el flujo por su baja capacidad.

El corte mínimo analiza capacidades.

La intermediación analiza estructura de rutas.

---

### 3.10.64. Relación con Graph SLAM

En un grafo de poses:

```text
vértices
→ poses

aristas
→ restricciones geométricas
```

Las centralidades pueden utilizarse como análisis auxiliar.

Ejemplos:

- detectar poses con muchas observaciones;
- localizar nodos puente entre submapas;
- seleccionar candidatos para visualización;
- identificar regiones estructurales;
- resumir un grafo grande;
- analizar comunicación multi-robot.

Sin embargo, estas métricas no calculan:

- residuos;
- jacobianos;
- covarianzas;
- correcciones de pose;
- consistencia geométrica;
- optimización no lineal.

Un nodo central no tiene por qué ser la pose más fiable.

---

### 3.10.65. Correctitud e interpretación responsable

Cada algoritmo debe verificarse desde dos perspectivas.

#### Correctitud computacional

- las fórmulas están bien implementadas;
- los parámetros son correctos;
- las puntuaciones cumplen propiedades esperadas;
- PageRank suma aproximadamente uno;
- la partición contiene todos los vértices;
- cada vértice tiene una comunidad cuando la partición es exclusiva;
- la modularidad coincide con una implementación de referencia.

#### Correctitud interpretativa

- la métrica representa la pregunta;
- los pesos tienen el significado adecuado;
- la dirección se usa correctamente;
- los resultados se contextualizan;
- las limitaciones se explican;
- no se confunde correlación estructural con causalidad.

Un cálculo numéricamente correcto puede conducir a una interpretación equivocada.

---

### 3.10.66. Resumen del apartado

Ideas principales:

- La importancia de un vértice depende del objetivo.
- No existe una única centralidad universal.
- El grado mide conexiones directas.
- En grafos dirigidos se distinguen entrada y salida.
- La fuerza suma pesos incidentes.
- La cercanía mide proximidad mediante caminos mínimos.
- La cercanía armónica ayuda con grafos desconectados.
- La intermediación mide participación en caminos mínimos.
- Un nodo puente puede tener poco grado y alta intermediación.
- La intermediación también puede calcularse para aristas.
- La centralidad de autovector valora conexiones con nodos importantes.
- PageRank reparte importancia mediante enlaces dirigidos.
- El amortiguamiento introduce saltos aleatorios.
- Los vértices colgantes requieren tratamiento.
- PageRank puede personalizarse.
- Una comunidad tiene muchas conexiones internas y pocas externas.
- Una comunidad no es lo mismo que una componente conectada.
- La modularidad compara conexiones internas con un modelo de referencia.
- Girvan-Newman elimina aristas de alta intermediación.
- La propagación de etiquetas puede ser rápida y no determinista.
- Louvain y Leiden buscan comunidades a varias escalas.
- El parámetro de resolución modifica el tamaño de los grupos.
- Diferentes métricas pueden producir rankings diferentes.
- Los desacuerdos entre métricas contienen información.
- Los resultados dependen de pesos, dirección y parámetros.
- Las comunidades deben validarse con conocimiento del dominio.
- En robótica pueden analizar mapas, comunicaciones y grafos semánticos.
- Estas métricas pueden complementar, pero no sustituir, Graph SLAM.

---

### 3.10.67. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Utiliza grados, vecinos, pesos y dirección |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Las métricas cambian según el tipo de grafo |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Proporciona la base de conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Las matrices y listas permiten calcular métricas |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Puede calcular distancias no ponderadas |
| [3.2. Búsqueda en profundidad: DFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#32-búsqueda-en-profundidad-dfs) | Ayuda a estudiar conectividad |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Cercanía e intermediación dependen de caminos mínimos |
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#35-otros-algoritmos-de-caminos-mínimos) | Permite calcular distancias en distintos tipos de redes |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | Distingue componentes de comunidades |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Contrasta cuellos de botella estructurales y de capacidad |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación) | Permite estudiar lugares importantes |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento) | La centralidad puede orientar prioridades |
| [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas) | PageRank puede analizar transiciones dirigidas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam) | Las métricas pueden analizar la estructura del grafo de poses |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#6-8-slam-multi-robot) | Permite estudiar submapas, enlaces y comunicación |

---

### 3.10.68. Siguiente lectura recomendada

Después de estudiar centralidad, PageRank y comunidades, las siguientes lecturas recomendadas son:

1. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#42-grafos-para-navegación)  
   Para interpretar la centralidad como importancia de lugares.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#43-grafos-para-planificación-de-movimiento)  
   Para utilizar la estructura del grafo durante la planificación.

3. [4.4. Planificación de tareas y máquinas de estados](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-4-grafos-para-planificacion-de-tareas)  
   Para relacionar grafos dirigidos con comportamiento robótico.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#62-pose-graph-slam)  
   Para distinguir análisis estructural y optimización geométrica.

5. [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(7)#6-8-slam-multi-robot)  
   Para estudiar comunidades, enlaces entre submapas y redes de comunicación.

> **Idea de continuidad:**  
> Las métricas de centralidad permiten identificar vértices relevantes y la detección de comunidades permite reconocer grupos internos. Estas herramientas preparan el análisis de mapas, redes de robots y grafos semánticos en los apartados de aplicaciones.

---

---

### Mini resumen del apartado 3

BFS, DFS, Dijkstra, A*, árboles de expansión, Union-Find, DAG, flujos y medidas de importancia resuelven preguntas distintas sobre un grafo. Elegir el algoritmo correcto exige conocer la estructura y el objetivo del problema.

---

## 🔝 Volver a los índices

- [Volver al índice de esta página](#indice-grafos-2)
- [Volver al índice maestro de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)

## ➡️ Continuaciones

- [Grafos-(3) — 4–5.2 · Robótica e inicio de optimización](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(4) — 5.3–5.7 · Coste, incertidumbre y optimización no lineal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(5) — 6–6.3 · Introducción a Graph SLAM, pose graph y loop closure](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(6) — 6.4–6.7 · Landmarks, asociación de datos y robustez](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)
- [Grafos-(7) — 6.8–8.10 · Multi-robot, herramientas, ejercicios y Proyecto Final](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

[🏠 Volver a la Wiki Principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
