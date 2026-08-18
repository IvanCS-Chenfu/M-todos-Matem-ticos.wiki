<a id="grafos-2"></a>

# Grafos (2)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **3.7** y reúne el temario hasta el apartado **4.4**.

## ⬅️ Página anterior

[Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

## ➡️ Páginas siguientes

[Ir a la página 3 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))

[Ir a la página 4 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))

[Ir a la página 5 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))

---

<a id="indice-grafos-2"></a>

## 📑 Índice de esta segunda página

3. **Continuación de algoritmos fundamentales**
   - [3.7. Union-Find y componentes conectadas](#3-7-union-find-y-componentes-conectadas)
   - [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](#3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico)
   - [3.9. Flujo máximo y cortes mínimos](#3-9-flujo-maximo-y-cortes-minimos)
   - [3.10. Centralidad, PageRank y comunidades](#3-10-centralidad-pagerank-y-comunidades)

4. [Grafos aplicados a robótica](#4-grafos-aplicados-a-robotica)
   - [4.1. Por qué los grafos son importantes en robótica](#4-1-por-que-los-grafos-son-importantes-en-robotica)
   - [4.2. Grafos para navegación](#4-2-grafos-para-navegacion)
   - [4.3. Grafos para planificación de movimiento](#4-3-grafos-para-planificacion-de-movimiento)
   - [4.4. Grafos para planificación de tareas](#4-4-grafos-para-planificacion-de-tareas)
   - [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)

---

<a id="3-7-union-find-y-componentes-conectadas"></a>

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
    click MST "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal" "Ir a 3.6. Árboles de expansión mínima"
    click BASE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#364-qué-es-un-árbol-de-expansión" "Ir a 3.6.4. Qué es un árbol de expansión"
    click PROP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3610-propiedad-del-corte" "Ir a 3.6.10. Propiedad del corte"
    click PRIM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3613-algoritmo-de-prim" "Ir a 3.6.13. Algoritmo de Prim"
    click KRUSKAL "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3619-algoritmo-de-kruskal" "Ir a 3.6.19. Algoritmo de Kruskal"
    click UF "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3621-union-find-en-kruskal" "Ir a 3.6.21. Union-Find en Kruskal"
    click COMP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3625-comparación-entre-prim-y-kruskal" "Ir a 3.6.25. Comparación"
    click APP "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3626-aplicaciones-generales" "Ir a 3.6.26. Aplicaciones"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3629-código-del-apartado" "Ir a 3.6.29. Código del apartado"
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
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | Contrasta caminos mínimos con expansión mínima |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas) | Union-Find es la estructura principal de Kruskal |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación) | Un MST puede actuar como esqueleto de conectividad |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#43-grafos-para-planificación-de-movimiento) | Permite comparar coste de infraestructura y coste de trayectoria |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam) | Un MST puede ser auxiliar, pero no sustituye cierres de bucle |

---

### 3.6.43. Siguiente lectura recomendada

Después de estudiar Prim y Kruskal, la lectura más directa es:

1. [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#37-union-find-y-componentes-conectadas)  
   Para profundizar en la estructura que utiliza Kruskal.

2. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar estructuras acíclicas dirigidas.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#42-grafos-para-navegación)  
   Para analizar cuándo una red mínima es suficiente y cuándo se necesita redundancia.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#62-pose-graph-slam)  
   Para distinguir un árbol de conexión de un grafo de restricciones redundantes.

> **Idea de continuidad:**  
> Kruskal necesita saber qué vértices pertenecen a la misma componente. El siguiente apartado estudiará Union-Find y los algoritmos para identificar componentes conectadas.

---

---

<a id="continuacion-en-grafos-2"></a>

## ➡️ Continuación de la hoja en Grafos (2)

La primera página termina aquí para mantener el documento dentro del tamaño admitido por la wiki y conservar una navegación rápida.

La continuación se encuentra en:

### [Abrir Grafos (2) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2))

En la segunda página se desarrollan los apartados restantes:

- **3.7–3.10. Algoritmos fundamentales:** Union-Find y componentes conectadas, grafos dirigidos acíclicos y ordenamiento topológico, flujo máximo y cortes mínimos, centralidad, PageRank y comunidades.
- **4. Grafos aplicados a robótica:** navegación, planificación de movimiento y tareas, y grafos de conocimiento o semánticos.
- **5. Matemáticas para optimización en grafos:** restricciones, errores, mínimos cuadrados, incertidumbre, priors, optimización no lineal y jacobianos.
- **6. Graph SLAM:** poses, cierres de bucle, landmarks, asociación de datos, funciones robustas y SLAM multi-robot.
- **7. Herramientas, ejercicios y proyecto final:** librerías, demostraciones y un proyecto guiado de Graph SLAM 2D.
- **8. Resumen, códigos y conexiones:** síntesis de contenidos, demos y relaciones con otras disciplinas.

> **Siguiente lectura recomendada:**  
> [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#3-7-union-find-y-componentes-conectadas)

---

[⬆️ Volver al índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)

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
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal) | Kruskal utiliza Union-Find |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Permite contrastar conectividad no dirigida con estructura dirigida |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Las componentes indican regiones alcanzables |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Evita planificar entre estados desconectados |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam) | Un mapa puede contener regiones todavía no relacionadas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Union-Find puede mantener conectividad entre subgrafos |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#68-slam-multi-robot) | Las correspondencias pueden fusionar componentes de mapas |

---

### 3.7.44. Siguiente lectura recomendada

Después de estudiar Union-Find y componentes conectadas, las siguientes lecturas recomendadas son:

1. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar dependencias dirigidas sin ciclos.

2. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos)  
   Para profundizar en cortes y capacidad de conexión.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para aplicar componentes a regiones alcanzables.

4. [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#68-slam-multi-robot)  
   Para analizar la fusión de submapas y grafos de distintos robots.

> **Idea de continuidad:**  
> Union-Find organiza conectividad no dirigida mediante conjuntos disjuntos. El siguiente apartado estudiará grafos dirigidos acíclicos, donde la ausencia de ciclos permite ordenar dependencias.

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
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | La programación dinámica usa dependencias entre subproblemas |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | Contrasta conectividad no dirigida con dependencias dirigidas |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Continúa con algoritmos sobre grafos dirigidos |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Permite modelar dependencias entre acciones |
| [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos) | Contrasta flujos acíclicos con transiciones recurrentes |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Distingue un DAG de tareas de un grafo de restricciones |

---

### 3.8.47. Siguiente lectura recomendada

Después de estudiar DAG y ordenamiento topológico, las siguientes lecturas recomendadas son:

1. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos)  
   Para estudiar cómo transportar una cantidad a través de una red dirigida.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento)  
   Para relacionar dependencias con secuencias de acciones.

3. [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos)  
   Para comparar un flujo acíclico con un sistema que puede regresar a estados anteriores.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam)  
   Para analizar por qué los ciclos son indeseables en dependencias, pero valiosos en estimación de poses.

> **Idea de continuidad:**  
> El orden topológico organiza tareas respetando precedencias. El siguiente apartado estudiará cómo maximizar el transporte de una magnitud a través de una red con capacidades.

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
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal) | Permite comparar distintos significados de corte |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | La alcanzabilidad residual forma una partición final |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Continúa el estudio de grafos dirigidos |
| [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades) | Cambia de optimización de transporte a análisis estructural |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Las capacidades pueden representar congestión o límites |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | El flujo puede actuar como capa de asignación |
| [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-slam-multi-robot) | Puede modelar comunicación y distribución de tareas |

---

### 3.9.55. Siguiente lectura recomendada

Después de estudiar flujo máximo y cortes mínimos, las siguientes lecturas recomendadas son:

1. [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades)  
   Para estudiar la importancia estructural de vértices y grupos.

2. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para relacionar capacidades con congestión y accesibilidad.

3. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento)  
   Para distinguir flujo agregado y trayectorias individuales.

4. [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-slam-multi-robot)  
   Para analizar asignación, comunicación y coordinación entre robots.

> **Idea de continuidad:**  
> El flujo máximo estudia cuánto puede atravesar una red y el corte mínimo identifica su cuello de botella. El siguiente apartado analizará qué vértices son más importantes y cómo se forman comunidades dentro de un grafo.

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
| [3.5. Otros algoritmos de caminos mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#35-otros-algoritmos-de-caminos-mínimos) | Permite calcular distancias en distintos tipos de redes |
| [3.7. Union-Find y componentes conectadas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#37-union-find-y-componentes-conectadas) | Distingue componentes de comunidades |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Contrasta cuellos de botella estructurales y de capacidad |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Permite estudiar lugares importantes |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | La centralidad puede orientar prioridades |
| [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos) | PageRank puede analizar transiciones dirigidas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Las métricas pueden analizar la estructura del grafo de poses |
| [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-slam-multi-robot) | Permite estudiar submapas, enlaces y comunicación |

---

### 3.10.68. Siguiente lectura recomendada

Después de estudiar centralidad, PageRank y comunidades, las siguientes lecturas recomendadas son:

1. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para interpretar la centralidad como importancia de lugares.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento)  
   Para utilizar la estructura del grafo durante la planificación.

3. [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos)  
   Para relacionar grafos dirigidos con comportamiento robótico.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam)  
   Para distinguir análisis estructural y optimización geométrica.

5. [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-slam-multi-robot)  
   Para estudiar comunidades, enlaces entre submapas y redes de comunicación.

> **Idea de continuidad:**  
> Las métricas de centralidad permiten identificar vértices relevantes y la detección de comunidades permite reconocer grupos internos. Estas herramientas preparan el análisis de mapas, redes de robots y grafos semánticos en los apartados de aplicaciones.

---

<a id="4-grafos-aplicados-a-robotica"></a>

# 4. Grafos aplicados a robótica

## Bibliografía y enlaces de interés

- [Steven M. LaValle — Planning Algorithms](https://lavalle.pl/planning/) — Referencia general sobre planificación discreta, planificación de movimiento y algoritmos empleados en robótica.
- [Nav2 — Selecting a Planning Algorithm](https://docs.nav2.org/setup_guides/algorithm/select_algorithm.html) — Documentación de ROS 2/Nav2 sobre planificadores basados en Dijkstra, A*, Theta* y otras técnicas.
- [Semantic Mapping for Mobile Robotics Tasks: A Survey](https://doi.org/10.1016/j.robot.2014.12.006) — Revisión sobre mapas semánticos, mapas topológicos, navegación y representación de conocimiento.
- [A Survey of Semantic Reasoning Frameworks for Robotic Systems](https://doi.org/10.1016/j.robot.2022.104294) — Revisión sobre representación y razonamiento de conocimiento en sistemas robóticos.
- [Semantics for Robotic Mapping, Perception and Interaction: A Survey](https://arxiv.org/abs/2101.00443) — Visión general del uso de información semántica en percepción, mapas, navegación e interacción robótica.


Los grafos son una herramienta especialmente útil en robótica porque permiten representar sistemas formados por muchas entidades relacionadas.

Un robot no trabaja únicamente con valores aislados. Trabaja con relaciones como:

```text
una pose está conectada con la siguiente
un lugar conduce a otro
una tarea depende de otra
un sensor observa un objeto
un robot se comunica con otro
una configuración puede transformarse en otra
```

Estas relaciones pueden representarse mediante:

```text
vértices
+
aristas
```

A partir de esta representación es posible aplicar algoritmos de búsqueda, planificación, optimización, asignación, conectividad, estimación, coordinación y toma de decisiones.

En esta parte del temario se estudiará cómo aparecen los grafos en problemas robóticos reales. Los conceptos matemáticos vistos anteriormente se reutilizarán con nuevas interpretaciones.

```text
BFS y Dijkstra
→ navegación y búsqueda de rutas

A*
→ planificación informada

DAG
→ dependencias entre tareas

Flujo máximo
→ asignación y distribución de recursos

Centralidad
→ lugares importantes y nodos de comunicación

Optimización de grafos
→ SLAM y estimación de poses
```

> **Idea principal de la sección 4:**  
> En robótica, un grafo no es solo una estructura abstracta. Es una representación computacional de lugares, poses, configuraciones, tareas, objetos, observaciones y relaciones físicas o lógicas.

---

## 🧠 Mapa de la sección 4

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC4["4. Grafos aplicados a robótica"]

    SEC4 --> SEC41["4.1. Por qué los grafos son importantes"]
    SEC4 --> SEC42["4.2. Grafos para navegación"]
    SEC4 --> SEC43["4.3. Grafos para planificación de movimiento"]
    SEC4 --> SEC44["4.4. Grafos en percepción y representación del entorno"]
    SEC4 --> SEC45["4.5. Grafos en manipulación"]
    SEC4 --> SEC46["4.6. Grafos en coordinación multi-robot"]

    SEC41 --> REP["Entidades y relaciones"]
    SEC42 --> NAV["Mapas topológicos y rutas"]
    SEC43 --> PLAN["Estados y movimientos válidos"]
    SEC44 --> PER["Objetos, escenas y semántica"]
    SEC45 --> MAN["Configuraciones y acciones"]
    SEC46 --> MULTI["Comunicación y asignación"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC4,SEC41,SEC42,SEC43,SEC44,SEC45,SEC46 section;
    class REP,NAV,PLAN,PER,MAN,MULTI item;

    click SEC4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-grafos-aplicados-a-robótica" "Ir a la sección 4"
    click SEC41 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica" "Ir a 4.1"
    click SEC42 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación" "Ir a 4.2"
    click SEC43 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento" "Ir a 4.3"
    click SEC44 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-en-percepción-y-representación-del-entorno" "Ir a 4.4"
    click SEC45 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-en-manipulación" "Ir a 4.5"
    click SEC46 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#46-grafos-en-coordinación-multi-robot" "Ir a 4.6"
```

---

<a id="4-1-por-que-los-grafos-son-importantes-en-robotica"></a>

## 4.1. Por qué los grafos son importantes en robótica

La robótica combina percepción, movimiento, planificación, control, comunicación, estimación y toma de decisiones.

En todos estos problemas aparecen dos elementos fundamentales:

```text
entidades
+
relaciones entre entidades
```

Un grafo proporciona una forma natural de representar ambos elementos.

```text
vértices
→ entidades, estados, poses, lugares, tareas, objetos o robots

aristas
→ conexiones, movimientos, mediciones, dependencias, observaciones o comunicaciones
```

Esta representación permite transformar un problema robótico complejo en una estructura matemática sobre la que pueden aplicarse algoritmos conocidos.

Ejemplos:

```text
Mapa de navegación
→ lugares conectados por caminos

Planificación de movimiento
→ configuraciones conectadas por movimientos válidos

SLAM
→ poses conectadas por mediciones relativas

Manipulación
→ estados del robot conectados por acciones

Percepción
→ objetos conectados por relaciones espaciales

Misión
→ tareas conectadas por dependencias

Multi-robot
→ robots conectados por comunicación o cooperación
```

> **Idea principal:**  
> Los grafos son importantes en robótica porque permiten representar no solo los elementos de un sistema, sino también las relaciones que hacen que esos elementos formen un problema completo.

---

### 4.1.1. Mapa del apartado

```mermaid
%%{init: {"flowchart": {"useMaxWidth": true, "htmlLabels": true, "curve": "basis"}, "theme": "default"}}%%
flowchart LR
    SEC4["4. Grafos aplicados a robótica"]
    SEC41["4.1. Por qué los grafos son importantes en robótica"]

    SEC4 --> SEC41

    SEC41 --> MODEL["Modelado de entidades y relaciones"]
    SEC41 --> NAV["Navegación"]
    SEC41 --> PLAN["Planificación"]
    SEC41 --> PER["Percepción"]
    SEC41 --> MAN["Manipulación"]
    SEC41 --> TASK["Tareas y comportamiento"]
    SEC41 --> SLAM["SLAM y estimación"]
    SEC41 --> MULTI["Sistemas multi-robot"]
    SEC41 --> SEM["Conocimiento semántico"]
    SEC41 --> ROS["ROS 2 y arquitectura"]
    SEC41 --> CODE["Código, imagen y vídeo"]

    MODEL --> NODE["Qué representa un vértice"]
    MODEL --> EDGE["Qué representa una arista"]
    NAV --> TOPO["Mapas topológicos"]
    PLAN --> SEARCH["Búsqueda sobre estados"]
    PER --> SCENE["Grafos de escena"]
    MAN --> CONF["Espacio de configuraciones"]
    SLAM --> FACTOR["Grafos de factores y poses"]
    MULTI --> COMM["Comunicación y coordinación"]
    SEM --> KNOW["Grafos de conocimiento"]

    classDef section fill:#eef6ff,stroke:#0969da,stroke-width:1.5px;
    classDef item fill:#ffffff,stroke:#8c959f,stroke-width:1px;

    class SEC4,SEC41 section;
    class MODEL,NAV,PLAN,PER,MAN,TASK,SLAM,MULTI,SEM,ROS,CODE,NODE,EDGE,TOPO,SEARCH,SCENE,CONF,FACTOR,COMM,KNOW item;

    click SEC4 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4-grafos-aplicados-a-robótica" "Ir a 4. Grafos aplicados a robótica"
    click SEC41 "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica" "Ir a 4.1"
    click MODEL "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#414-la-robótica-como-un-problema-de-entidades-y-relaciones" "Ir al modelado"
    click NODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#416-qué-puede-representar-un-vértice" "Ir a los vértices"
    click EDGE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#417-qué-puede-representar-una-arista" "Ir a las aristas"
    click NAV "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4113-navegación" "Ir a navegación"
    click PLAN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4116-planificación-de-movimiento" "Ir a planificación"
    click PER "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4119-percepción-y-grafos-de-escena" "Ir a percepción"
    click MAN "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4122-manipulación-robótica" "Ir a manipulación"
    click TASK "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4125-tareas-misiones-y-comportamiento" "Ir a tareas"
    click SLAM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4128-slam-y-estimación" "Ir a SLAM"
    click MULTI "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4133-sistemas-multi-robot" "Ir a multi-robot"
    click SEM "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4136-grafos-semánticos-y-conocimiento" "Ir a grafos semánticos"
    click ROS "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4139-relación-con-ros-2" "Ir a ROS 2"
    click CODE "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4148-código-del-apartado" "Ir al código"
```

---

### 4.1.2. Objetivo del apartado

El objetivo es comprender por qué los grafos aparecen de forma recurrente en robótica y cómo una misma estructura matemática puede representar problemas muy diferentes.

Al finalizar deberías poder responder a preguntas como:

- ¿Por qué un robot necesita representar relaciones?
- ¿Qué puede representar un vértice?
- ¿Qué puede representar una arista?
- ¿Qué diferencia existe entre un mapa métrico y uno topológico?
- ¿Cómo se convierte un entorno en un grafo de navegación?
- ¿Cómo se representa la planificación de movimiento?
- ¿Qué relación existe entre grafos y espacio de configuraciones?
- ¿Cómo puede representarse una escena mediante objetos y relaciones?
- ¿Cómo se modelan las dependencias entre tareas?
- ¿Qué representa un vértice en un grafo de poses?
- ¿Qué representa una arista en Graph SLAM?
- ¿Por qué los ciclos son útiles en SLAM?
- ¿Qué es un grafo de factores?
- ¿Cómo aparecen grafos en la fusión sensorial?
- ¿Cómo se representa una red de comunicación multi-robot?
- ¿Cómo se asignan tareas mediante grafos?
- ¿Qué es un grafo semántico?
- ¿Qué relación existe entre ROS 2 y los grafos?
- ¿Cómo elegir el tipo de grafo adecuado?
- ¿Qué ventajas y limitaciones tiene esta abstracción?

---

### 4.1.3. Motivación: un robot trabaja con relaciones

Un robot no percibe elementos completamente aislados.

Percibe relaciones como:

```text
la puerta está junto a la pared
el objeto está sobre la mesa
la habitación está conectada con el pasillo
la pose actual depende de la pose anterior
la cámara observa un landmark
una tarea requiere que otra haya terminado
un robot puede comunicarse con otro
```

Estas relaciones son tan importantes como las entidades.

Ejemplo:

```text
Mesa
Objeto
Robot
Habitación
```

La lista anterior describe elementos, pero no explica cómo interactúan.

Al añadir relaciones:

```text
Objeto ─ está sobre → Mesa
Robot ─ está dentro → Habitación
Robot ─ observa → Objeto
Habitación ─ conectada con → Pasillo
```

aparece una estructura útil para razonar.

El grafo convierte una colección de datos en una representación relacional.

---

### 4.1.4. La robótica como un problema de entidades y relaciones

Muchos problemas robóticos pueden expresarse como:

```text
conjunto de entidades
+
conjunto de relaciones
+
objetivo
```

Ejemplo de navegación:

```text
entidades
→ lugares

relaciones
→ caminos transitables

objetivo
→ llegar a un destino
```

Ejemplo de SLAM:

```text
entidades
→ poses y landmarks

relaciones
→ mediciones

objetivo
→ estimar estados consistentes
```

Ejemplo de tareas:

```text
entidades
→ acciones

relaciones
→ dependencias

objetivo
→ encontrar una secuencia válida
```

La estructura matemática puede ser similar, aunque la interpretación cambie.

---

### 4.1.5. El significado depende del modelo

Un vértice no significa siempre lo mismo. Una arista tampoco.

| Aplicación | Vértice | Arista |
|---|---|---|
| Navegación | Lugar | Camino transitable |
| Planificación | Estado | Movimiento posible |
| Manipulación | Configuración | Acción o transición |
| SLAM | Pose o landmark | Medición |
| Tareas | Acción | Dependencia |
| Percepción | Objeto | Relación espacial |
| Multi-robot | Robot | Comunicación |
| Conocimiento | Concepto | Relación semántica |
| ROS 2 | Nodo computacional | Comunicación lógica |

Antes de aplicar un algoritmo debe definirse con precisión qué representa cada elemento.

---

### 4.1.6. Qué puede representar un vértice

Un vértice puede representar:

- una pose;
- una posición;
- una orientación;
- una habitación;
- una intersección;
- una celda;
- una configuración articular;
- un estado dinámico;
- una observación;
- un landmark;
- un objeto;
- una tarea;
- una acción;
- un robot;
- un sensor;
- un concepto;
- una región;
- un submapa.

Ejemplo:

```text
v_i = (x_i, y_i, θ_i)
```

puede representar una pose bidimensional.

Otro ejemplo:

```text
q_i = (q₁, q₂, ..., q_n)
```

puede representar una configuración de un manipulador.

El identificador del vértice y su estado asociado no deben confundirse.

```text
identificador
→ permite referirse al nodo

estado
→ contiene la información robótica
```

---

### 4.1.7. Qué puede representar una arista

Una arista puede representar:

- una conexión física;
- un movimiento permitido;
- una transición;
- una medición relativa;
- una observación;
- una dependencia;
- una comunicación;
- una compatibilidad;
- una restricción;
- una relación semántica;
- una transformación geométrica.

Ejemplo de navegación:

```text
A — B
```

puede indicar que existe un camino entre dos lugares.

Ejemplo de SLAM:

```text
x_i ─ z_ij → x_j
```

puede indicar una medición relativa entre poses.

Ejemplo de tareas:

```text
A → B
```

puede significar que `A` debe terminar antes que `B`.

---

### 4.1.8. Atributos de vértices y aristas

#### Atributos de vértices

- coordenadas;
- orientación;
- velocidad;
- clase semántica;
- nivel de batería;
- estado de una tarea;
- robot responsable;
- incertidumbre;
- tiempo.

#### Atributos de aristas

- distancia;
- tiempo;
- energía;
- riesgo;
- capacidad;
- confianza;
- covarianza;
- transformación;
- probabilidad;
- disponibilidad.

Ejemplo:

```text
Pasillo A → Pasillo B
distancia = 7,4 m
tiempo estimado = 12 s
riesgo = 0,15
```

El algoritmo debe interpretar correctamente cada atributo.

---

### 4.1.9. Grafos dirigidos y no dirigidos

#### Grafo no dirigido

Se utiliza cuando la relación es simétrica.

```text
A — B
```

Puede representar proximidad, conexión física bidireccional, comunicación simétrica o similitud.

#### Grafo dirigido

Se utiliza cuando la relación tiene sentido.

```text
A → B
```

Puede representar movimiento permitido solo en una dirección, dependencia, observación, flujo de información o transición.

La dirección debe pertenecer al significado del problema, no a una decisión estética.

---

### 4.1.10. Grafos ponderados

Una arista puede tener un peso:

```text
w(u, v)
```

En robótica puede representar:

- distancia;
- duración;
- energía;
- riesgo;
- probabilidad;
- error;
- confianza;
- capacidad;
- coste de maniobra.

Debe explicarse:

```text
qué significa el peso
si se minimiza o maximiza
si es aditivo
si puede ser negativo
si cambia con el tiempo
```

Una distancia y una confianza no se utilizan de la misma forma.

---

### 4.1.11. Grafos estáticos y dinámicos

Un grafo estático conserva sus vértices y aristas durante el cálculo.

Un grafo dinámico puede cambiar debido a:

- obstáculos que bloquean caminos;
- robots que entran o salen;
- nuevos landmarks;
- pérdida de comunicaciones;
- tareas completadas;
- puertas que se abren;
- objetos que se mueven;
- nuevas observaciones.

Un algoritmo robótico puede necesitar actualizar el grafo y recalcular solo la parte afectada.

---

### 4.1.12. Abstracción: simplificar sin perder lo importante

Un grafo no representa necesariamente todos los detalles físicos.

```text
Habitación A — Pasillo — Habitación B
```

puede ignorar geometría exacta, anchura, obstáculos móviles y dinámica.

Esta simplificación es útil para preguntar:

```text
¿existe una ruta entre las habitaciones?
```

Puede ser insuficiente para preguntar:

```text
¿puede atravesar el pasillo un robot de 1,2 m de ancho?
```

La calidad del modelo depende de conservar la información necesaria para la tarea.

---

### 4.1.13. Navegación

En navegación, los vértices pueden representar lugares:

```text
entrada
pasillo
habitación
ascensor
estación de carga
```

Las aristas representan conexiones transitables.

Los pesos pueden representar distancia, tiempo, energía, riesgo o congestión.

Después pueden aplicarse BFS, Dijkstra, A* y algoritmos de conectividad.

---

### 4.1.14. Mapas métricos y mapas topológicos

#### Mapa métrico

Representa geometría detallada mediante rejillas, nubes de puntos, mapas de características o mallas.

#### Mapa topológico

```text
vértice
→ región o lugar significativo

arista
→ posibilidad de desplazamiento
```

Los dos tipos pueden combinarse:

```text
grafo topológico
→ selecciona habitaciones y pasillos

mapa métrico local
→ genera la trayectoria concreta
```

---

### 4.1.15. De una rejilla a un grafo

Una rejilla de ocupación puede interpretarse como un grafo.

```text
celda libre
→ vértice

movimiento permitido entre celdas
→ arista
```

Los obstáculos no se convierten en vértices transitables.

El coste puede depender de longitud, proximidad a obstáculos, pendiente, terreno o riesgo.

---

### 4.1.16. Planificación de movimiento

En planificación de movimiento, un vértice representa un estado del robot y una arista una transición válida.

```text
q_i → q_j
```

puede indicar que el robot puede desplazarse entre ambas configuraciones sin colisionar.

La planificación busca un camino desde el estado inicial hasta el estado objetivo.

---

### 4.1.17. Espacio de configuraciones

Para un manipulador:

```text
q = (q₁, q₂, ..., q_n)
```

Cada punto representa una postura completa.

Un grafo de planificación puede construirse mediante muestras:

```text
muestra válida
→ vértice

conexión local sin colisión
→ arista
```

Este principio aparece en PRM, RRT, RRT*, grafos de visibilidad y lattice planners.

---

### 4.1.18. Búsqueda sobre estados

Una vez construido el grafo, la planificación consiste en encontrar un camino válido y conveniente.

```text
BFS
→ pocos movimientos

Dijkstra
→ mínimo coste acumulado

A*
→ mínimo coste con heurística

D*
→ replanificación ante cambios
```

Un buen algoritmo no corrige automáticamente un grafo mal modelado.

---

### 4.1.19. Percepción y grafos de escena

Una escena puede representarse mediante:

```text
vértices
→ objetos o regiones

aristas
→ relaciones espaciales o semánticas
```

Ejemplo:

```text
Taza ─ sobre → Mesa
Mesa ─ dentro de → Cocina
Robot ─ frente a → Mesa
Puerta ─ conecta → Cocina
```

Esto permite consultar qué objetos hay sobre una mesa, qué habitaciones conecta una puerta o qué elementos están cerca del robot.

---

### 4.1.20. Asociación de datos

En percepción y SLAM aparece la pregunta:

```text
¿esta observación corresponde a un elemento ya conocido?
```

Puede construirse un grafo bipartito:

```text
observaciones
↔
landmarks o detecciones previas
```

Una arista representa compatibilidad y puede ponderarse mediante similitud, distancia, probabilidad o coste.

---

### 4.1.21. Grafos de conocimiento y semántica

Un robot puede necesitar conocimiento no puramente geométrico.

```text
una taza es un recipiente
una cocina contiene electrodomésticos
una puerta conecta habitaciones
```

En un grafo de conocimiento:

```text
vértices
→ conceptos, objetos, lugares o acciones

aristas
→ relaciones semánticas
```

Esto permite integrar percepción, lenguaje, razonamiento, planificación y memoria.

---

### 4.1.22. Manipulación robótica

En manipulación, los grafos pueden representar configuraciones articulares, agarres, contactos, objetos, acciones o secuencias de montaje.

```text
objeto sobre mesa
      ↓
objeto agarrado
      ↓
objeto transportado
      ↓
objeto depositado
```

Cada arista puede representar agarrar, soltar, mover, reorientar o insertar.

---

### 4.1.23. Grafos de agarre

Cada vértice puede representar un agarre candidato.

Las aristas pueden indicar:

- posibilidad de cambiar de agarre;
- compatibilidad con una postura;
- transición mediante una superficie;
- accesibilidad.

El peso puede representar estabilidad, esfuerzo, riesgo de colisión o coste de transición.

---

### 4.1.24. Ensamblaje y precedencias

En ensamblaje, algunas operaciones deben preceder a otras.

```text
colocar base
      ↓
insertar soporte
      ↓
atornillar pieza
      ↓
realizar inspección
```

Si no existen ciclos dirigidos, puede utilizarse un DAG y un orden topológico.

---

### 4.1.25. Tareas, misiones y comportamiento

Una misión puede descomponerse en:

```text
explorar
localizar objeto
acercarse
agarrar
transportar
depositar
regresar
```

Las aristas pueden representar precedencia, condición, dependencia de datos, disponibilidad de recursos o sincronización.

---

### 4.1.26. Máquinas de estados

Una máquina de estados puede representarse como un grafo dirigido.

```text
vértice
→ estado

arista
→ transición
```

A diferencia de un DAG, puede contener ciclos porque el robot puede regresar a estados anteriores.

---

### 4.1.27. Árboles de comportamiento y grafos

Los árboles de comportamiento organizan acciones mediante nodos de control y ejecución.

Aunque su estructura principal es un árbol, un sistema completo puede compartir condiciones, recursos, datos y acciones.

Los grafos ayudan a estudiar dependencias, reutilización, flujo de información y recursos compartidos.

---

### 4.1.28. SLAM y estimación

En SLAM, el robot estima simultáneamente su trayectoria y un mapa.

```text
x₀ ─ z₀₁ → x₁ ─ z₁₂ → x₂
│                       │
└────── z₀₂ ────────────┘
```

Los vértices pueden representar poses y las aristas mediciones relativas.

El objetivo no es encontrar un camino, sino ajustar los estados para que sean coherentes con las mediciones.

---

### 4.1.29. Grafo de poses

En un grafo de poses:

```text
x_i
→ pose del robot

z_ij
→ medición relativa entre x_i y x_j
```

Las aristas pueden proceder de odometría, LiDAR, visión, cierres de bucle o correspondencias entre robots.

Cada medición puede incluir una covarianza o matriz de información.

---

### 4.1.30. Cierres de bucle

Un cierre de bucle aparece cuando el robot reconoce un lugar visitado anteriormente.

```text
x₀ → x₁ → x₂ → x₃ → x₄
↑                   │
└──── observación ──┘
```

La nueva restricción permite detectar la deriva acumulada.

En este contexto, los ciclos son útiles. Esto contrasta con un DAG de tareas, donde un ciclo puede representar una dependencia imposible.

---

### 4.1.31. Grafos de factores

Un grafo de factores distingue variables y factores.

Las variables pueden ser poses, landmarks, velocidades, sesgos o calibraciones.

Los factores representan mediciones o restricciones.

```text
x₀ ─ factor de odometría ─ x₁
x₁ ─ factor visual ─ landmark
x₂ ─ factor GPS ─ referencia global
```

---

### 4.1.32. Fusión sensorial

Un sistema puede combinar odometría, IMU, cámara, LiDAR, GPS y landmarks.

```text
IMU
→ relaciona estados consecutivos

GPS
→ conecta una pose con una referencia global

Cámara
→ conecta una pose con landmarks

Cierre de bucle
→ conecta poses alejadas
```

Un grafo de factores permite integrar estas relaciones dentro de una estimación común.

---

### 4.1.33. Sistemas multi-robot

En un sistema multi-robot, los vértices pueden representar robots, poses, submapas, tareas o zonas.

Las aristas pueden representar comunicación, observaciones inter-robot, colaboración, proximidad o transferencia de información.

Los algoritmos de conectividad y centralidad permiten detectar fragmentación y nodos críticos.

---

### 4.1.34. Asignación de tareas

Puede construirse un grafo bipartito:

```text
robots
↔
tareas
```

Una arista indica que un robot puede realizar una tarea.

El peso puede representar tiempo, energía, distancia, prioridad o calidad esperada.

Después pueden aplicarse emparejamiento, flujo máximo o asignación de coste mínimo.

---

### 4.1.35. Coordinación y comunicación

La red de comunicación puede cambiar por distancia, obstáculos, interferencias, batería o ancho de banda.

Un grafo dinámico permite estudiar conectividad, rutas de mensajes, redundancia, nodos críticos, comunidades y tolerancia a fallos.

La conectividad de movimiento y la conectividad de comunicación pueden ser grafos diferentes.

---

### 4.1.36. Grafos semánticos y memoria robótica

Un robot puede combinar geometría y significado.

```text
Cocina
├── contiene → Mesa
├── contiene → Frigorífico
└── conectada con → Pasillo
```

También puede organizar experiencias como un grafo:

```text
vértices
→ episodios, lugares, objetos o eventos

aristas
→ relaciones temporales, espaciales o semánticas
```

---

### 4.1.37. Grafos en aprendizaje automático para robótica

Algunos modelos trabajan directamente con grafos:

- redes neuronales de grafos;
- paso de mensajes;
- clasificación de nodos;
- predicción de relaciones;
- representación de escenas;
- planificación aprendida.

El aprendizaje no elimina la necesidad de definir correctamente el grafo.

---

### 4.1.38. Relación con ROS 2

ROS 2 utiliza un grafo de computación para describir relaciones entre nodos, topics, servicios y acciones.

```text
Nodo cámara
     ↓ imagen
Nodo detector
     ↓ objetos
Nodo planificador
     ↓ objetivo
Nodo controlador
```

No debe confundirse automáticamente un nodo de ROS 2 con un vértice de un grafo matemático, aunque pueda modelarse de esa forma.

---

### 4.1.39. Topics, servicios y acciones como relaciones

#### Topic

```text
publicador → topic → suscriptor
```

#### Servicio

```text
cliente ↔ servidor
```

#### Acción

Representa una tarea de larga duración con objetivo, realimentación, resultado y cancelación.

Estas relaciones pueden analizarse como un grafo para estudiar dependencias y flujo de datos.

---

### 4.1.40. Un mismo robot utiliza varios grafos

Un sistema real puede mantener simultáneamente:

```text
grafo de navegación
grafo de tareas
grafo de poses
grafo de comunicación
grafo semántico
grafo de escenas
grafo de dependencias computacionales
```

Estos grafos no tienen por qué compartir los mismos vértices ni aristas.

---

### 4.1.41. Diferentes escalas de representación

Un entorno puede representarse a varias escalas.

```text
celda
→ pasillo
→ planta
→ edificio
→ objetivo de misión
```

Los grafos permiten construir jerarquías y cambiar de nivel según la decisión.

---

### 4.1.42. Ventajas de utilizar grafos

- separan entidades y relaciones;
- permiten reutilizar algoritmos;
- facilitan la interpretación;
- admiten actualizaciones;
- permiten integrar geometría, semántica y lógica;
- representan sistemas desde distintas escalas;
- ayudan a explicar decisiones.

---

### 4.1.43. Limitaciones de utilizar grafos

Un grafo puede perder información continua como geometría exacta, dinámica, aceleración, contacto o deformaciones.

También puede crecer demasiado:

```text
muchos estados
→ muchos vértices

muchas relaciones
→ muchas aristas
```

La abstracción debe equilibrar detalle y eficiencia.

---

### 4.1.44. Cómo elegir vértices y aristas

Para los vértices conviene preguntar:

```text
¿Qué entidades necesitan conservar un estado propio?
```

Para las aristas:

```text
¿Qué relación permite, mide o restringe el problema?
```

También debe decidirse si la relación es dirigida, ponderada, dinámica, probabilística o incierta.

---

### 4.1.45. Cómo elegir el algoritmo

| Pregunta | Algoritmo o familia |
|---|---|
| ¿Existe conexión? | BFS, DFS, componentes |
| ¿Cuál es la ruta más barata? | Dijkstra, A* |
| ¿Qué tareas pueden ejecutarse? | Orden topológico |
| ¿Cómo conectar todos los puntos? | Prim, Kruskal |
| ¿Cuánto puede transportarse? | Flujo máximo |
| ¿Qué nodo es importante? | Centralidad, PageRank |
| ¿Qué grupos aparecen? | Comunidades |
| ¿Cómo ajustar poses y mediciones? | Optimización de grafos |
| ¿Cómo asignar robots a tareas? | Emparejamiento, flujo, optimización |

Primero se define el modelo. Después se selecciona el algoritmo.

---

### 4.1.46. Ejemplo integrador

Supongamos un robot que debe recoger una pieza en una fábrica.

Puede utilizar:

```text
grafo de navegación
→ zonas y pasillos

grafo de tareas
→ localizar, navegar, agarrar y depositar

grafo de poses
→ odometría, visión y cierres de bucle

grafo semántico
→ pieza, estación y relaciones

grafo de comunicación
→ robot, estación base y servidor
```

La misión completa no utiliza un único grafo, sino varios modelos relacionados.

---

### 4.1.47. Errores comunes

| Error | Consecuencia |
|---|---|
| No definir qué representa cada vértice | El modelo resulta ambiguo |
| Añadir aristas sin significado | Se introducen relaciones falsas |
| Ignorar la dirección | Se permiten transiciones imposibles |
| Interpretar todo peso como distancia | Se optimiza la magnitud equivocada |
| Confundir coste y confianza | Se interpreta mal la relación |
| Usar un grafo no dirigido para dependencias | Se pierde la precedencia |
| Eliminar ciclos de un grafo de poses | Se pierden cierres de bucle |
| Confundir nodo de ROS 2 y pose | Se mezclan niveles diferentes |
| Convertir cada dato en un vértice | El grafo crece innecesariamente |
| No actualizar el grafo | El robot usa información obsoleta |
| Confundir ruta topológica y trayectoria ejecutable | Puede faltar geometría y control |
| Aplicar un algoritmo correcto a un modelo incorrecto | El resultado es inútil |

---

### 4.1.48. Código del apartado

El ejemplo completo se encuentra en el siguiente script del repositorio:

[Ver `01_grafos_en_robotica.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/01_grafos_en_robotica.py)

Este script construye seis grafos pequeños para mostrar que la misma estructura matemática —vértices y aristas— puede representar problemas robóticos muy diferentes:

- un mapa topológico para navegación;
- un grafo dirigido de dependencias entre tareas;
- un grafo de poses con odometría y cierre de bucle;
- un grafo semántico de objetos, robot y lugares;
- una red de comunicación multi-robot;
- un grafo de configuraciones para planificación de movimiento.

Las funciones que crean los grafos y calculan sus propiedades estructurales son las siguientes:

```python
def crear_grafo_navegacion():
    """
    Crea un mapa topológico.

    Vértices:
        lugares significativos.

    Aristas:
        caminos transitables.

    Pesos:
        distancia aproximada.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "Entrada",
        "Pasillo",
        "Taller",
        "Almacén",
        "Carga",
    ])

    graph.add_edges_from([
        ("Entrada", "Pasillo", {"distance": 4, "label": "camino · 4 m"}),
        ("Pasillo", "Taller", {"distance": 6, "label": "camino · 6 m"}),
        ("Pasillo", "Almacén", {"distance": 5, "label": "camino · 5 m"}),
        ("Almacén", "Carga", {"distance": 3, "label": "camino · 3 m"}),
        ("Taller", "Carga", {"distance": 7, "label": "camino · 7 m"}),
    ])

    positions = {
        "Entrada": (-2.5, 0.0),
        "Pasillo": (-0.8, 0.0),
        "Taller": (1.1, 1.25),
        "Almacén": (1.1, -1.25),
        "Carga": (2.8, 0.0),
    }

    return graph, positions


def crear_grafo_tareas():
    """
    Crea un DAG de tareas robóticas.

    Vértices:
        tareas.

    Aristas:
        relaciones de precedencia.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "Encender",
        "Sensores",
        "Localizar",
        "Planificar",
        "Navegar",
        "Recoger",
    ])

    graph.add_edges_from([
        ("Encender", "Sensores", {"label": "antes de"}),
        ("Sensores", "Localizar", {"label": "habilita"}),
        ("Localizar", "Planificar", {"label": "antes de"}),
        ("Planificar", "Navegar", {"label": "genera ruta"}),
        ("Navegar", "Recoger", {"label": "permite"}),
    ])

    positions = {
        "Encender": (-3.0, 0.0),
        "Sensores": (-1.8, 1.15),
        "Localizar": (-0.6, 0.0),
        "Planificar": (0.7, 1.15),
        "Navegar": (1.9, 0.0),
        "Recoger": (3.1, 1.15),
    }

    return graph, positions


def crear_grafo_poses():
    """
    Crea un pequeño grafo de poses.

    Vértices:
        poses del robot.

    Aristas:
        mediciones relativas.

    La arista x4→x0 representa un cierre de bucle.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "x0",
        "x1",
        "x2",
        "x3",
        "x4",
    ])

    graph.add_edges_from([
        ("x0", "x1", {"label": "odometría"}),
        ("x1", "x2", {"label": "odometría"}),
        ("x2", "x3", {"label": "odometría"}),
        ("x3", "x4", {"label": "odometría"}),
        ("x4", "x0", {"label": "cierre de bucle"}),
    ])

    positions = {
        "x0": (-2.1, -1.1),
        "x1": (-2.0, 1.1),
        "x2": (0.0, 1.65),
        "x3": (2.0, 1.1),
        "x4": (2.1, -1.1),
    }

    return graph, positions


def crear_grafo_semantico():
    """
    Crea un grafo de escena semántico.

    Vértices:
        objetos, robot y lugares.

    Aristas:
        relaciones espaciales o semánticas.
    """

    graph = nx.DiGraph()

    graph.add_nodes_from([
        "Robot",
        "Taza",
        "Mesa",
        "Cocina",
        "Puerta",
    ])

    graph.add_edges_from([
        ("Robot", "Taza", {"label": "observa"}),
        ("Taza", "Mesa", {"label": "sobre"}),
        ("Mesa", "Cocina", {"label": "dentro de"}),
        ("Robot", "Cocina", {"label": "está en"}),
        ("Puerta", "Cocina", {"label": "da acceso"}),
    ])

    positions = {
        "Robot": (-2.2, 0.0),
        "Taza": (-0.4, 1.35),
        "Mesa": (1.3, 1.15),
        "Cocina": (1.3, -1.2),
        "Puerta": (-0.5, -1.35),
    }

    return graph, positions


def crear_grafo_multi_robot():
    """
    Crea una red de comunicación multi-robot.

    Vértices:
        robots y estación base.

    Aristas:
        enlaces de comunicación.

    El atributo quality representa la calidad estimada del enlace.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "R1",
        "R2",
        "R3",
        "R4",
        "Base",
    ])

    graph.add_edges_from([
        ("R1", "R2", {"quality": 0.9, "label": "radio · 0,9"}),
        ("R2", "R3", {"quality": 0.7, "label": "radio · 0,7"}),
        ("R2", "R4", {"quality": 0.8, "label": "relé · 0,8"}),
        ("R4", "Base", {"quality": 0.95, "label": "Wi-Fi · 0,95"}),
        ("R3", "Base", {"quality": 0.6, "label": "radio · 0,6"}),
    ])

    positions = {
        "R1": (-2.6, 0.9),
        "R2": (-0.9, 0.9),
        "R3": (0.8, 1.4),
        "R4": (0.5, -0.9),
        "Base": (2.6, -0.1),
    }

    return graph, positions


def crear_grafo_planificacion():
    """
    Crea un grafo de configuraciones.

    Vértices:
        configuraciones válidas del robot.

    Aristas:
        movimientos locales sin colisión.

    El camino destacado conecta la configuración inicial con el objetivo.
    """

    graph = nx.Graph()

    graph.add_nodes_from([
        "q0",
        "q1",
        "q2",
        "q3",
        "q4",
        "q5",
    ])

    graph.add_edges_from([
        ("q0", "q1", {"cost": 1.0, "label": "giro"}),
        ("q1", "q2", {"cost": 1.2, "label": "extender"}),
        ("q2", "q5", {"cost": 1.0, "label": "aproximar"}),
        ("q0", "q3", {"cost": 1.4, "label": "alternativa"}),
        ("q3", "q4", {"cost": 1.1, "label": "reorientar"}),
        ("q4", "q5", {"cost": 1.3, "label": "aproximar"}),
        ("q2", "q4", {"cost": 0.9, "label": "transición"}),
    ])

    positions = {
        "q0": (-2.7, 0.0),
        "q1": (-1.2, 1.25),
        "q2": (0.5, 1.25),
        "q3": (-1.2, -1.25),
        "q4": (0.5, -1.25),
        "q5": (2.5, 0.0),
    }

    return graph, positions


def analizar_grafo(graph):
    """
    Calcula propiedades estructurales sencillas del ejemplo.
    """

    if graph.is_directed():
        connected = nx.is_weakly_connected(graph)
        acyclic = nx.is_directed_acyclic_graph(graph)
        cycles = 0 if acyclic else len(list(nx.simple_cycles(graph)))
    else:
        connected = nx.is_connected(graph)
        cycles = len(nx.cycle_basis(graph))
        acyclic = cycles == 0

    return {
        "nodes": graph.number_of_nodes(),
        "edges": graph.number_of_edges(),
        "directed": graph.is_directed(),
        "connected": connected,
        "acyclic": acyclic,
        "cycles": cycles,
    }
```

La función `analizar_grafo()` aplica comprobaciones diferentes según el tipo de grafo. En grafos dirigidos utiliza conectividad débil, comprueba si el grafo es un DAG y cuenta los ciclos dirigidos. En grafos no dirigidos comprueba la conectividad y obtiene los ciclos mediante una base de ciclos.

Los resultados estructurales de los seis ejemplos son:

| Ejemplo | Tipo | Vértices | Aristas | Conexo | Estructura |
|---|---:|---:|---:|---:|---|
| Navegación | No dirigido | 5 | 5 | Sí | 1 ciclo |
| Planificación de tareas | Dirigido | 6 | 5 | Sí | Acíclico, es un DAG |
| Grafo de poses | Dirigido | 5 | 5 | Sí | 1 ciclo dirigido, producido por el cierre de bucle |
| Percepción semántica | Dirigido | 5 | 5 | Sí | Acíclico |
| Coordinación multi-robot | No dirigido | 5 | 5 | Sí | 1 ciclo |
| Planificación de movimiento | No dirigido | 6 | 7 | Sí | 2 ciclos independientes |

Aunque todos los ejemplos se almacenan mediante objetos de NetworkX, el significado de los vértices, las aristas y sus atributos cambia en cada caso. Por ejemplo, el atributo de una arista puede representar una distancia, una precedencia, una medición relativa, una relación semántica, la calidad de una comunicación o el coste de un movimiento.

---

### 4.1.49. Resultado visual

[![Comparación de grafos aplicados a robótica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/01_grafos_en_robotica.png)](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/assets/04_robotica/01_grafos_en_robotica.png)

La imagen compara seis aplicaciones robóticas de los grafos en una única figura. En cada panel se indica qué representan los vértices, qué representan las aristas y qué tipo de problema puede resolverse sobre ese modelo.

En **navegación**, los vértices son lugares y las aristas son caminos ponderados por distancia. En **planificación de tareas**, las aristas dirigidas expresan precedencias entre acciones. El **grafo de poses** representa mediciones de odometría y destaca el cierre de bucle que conecta la pose final con la inicial. El **grafo semántico** relaciona el robot, los objetos y los lugares de una escena. La red **multi-robot** representa enlaces de comunicación con distinta calidad. Finalmente, el grafo de **planificación de movimiento** conecta configuraciones válidas mediante movimientos locales.

La codificación visual es común a los seis paneles: los vértices azules son vértices ordinarios; los vértices naranjas destacan estados iniciales, objetivos o elementos especialmente relevantes; las aristas grises representan relaciones normales; y las aristas rojas señalan una ruta, una transición o una restricción especialmente importante, como el cierre de bucle del grafo de poses.

---

### 4.1.50. Relación con optimización, incertidumbre y control

En algunos problemas el grafo define un espacio de búsqueda discreto.

```text
ruta
→ secuencia de vértices
```

En otros define un problema de optimización continua.

```text
grafo de poses
→ variables continuas y errores de medición
```

Las mediciones pueden almacenar covarianza, matriz de información o confianza.

Además, un plan sobre un grafo no ejecuta por sí solo el movimiento:

```text
grafo
→ plan
→ trayectoria
→ referencia
→ controlador
→ actuadores
```

---

### 4.1.51. Relación con tiempo, seguridad y explicabilidad

El tiempo puede representarse como orden, atributo o dimensión del estado.

Los grafos también pueden utilizarse para rutas de evacuación, zonas prohibidas, estados peligrosos, dependencias críticas y redundancia de comunicación.

Además permiten explicar decisiones:

```text
El robot eligió A → C → F
porque su coste era menor
y B → D estaba bloqueada.
```

---

### 4.1.52. Resumen del apartado

Ideas principales:

- La robótica trabaja con entidades y relaciones.
- Los vértices representan entidades o estados.
- Las aristas representan relaciones, mediciones o transiciones.
- El significado depende del modelo.
- Los atributos añaden distancia, riesgo, incertidumbre o capacidad.
- Los grafos pueden ser dirigidos, no dirigidos, ponderados y dinámicos.
- Un grafo es una abstracción y puede perder detalle físico.
- La navegación utiliza lugares y conexiones.
- Una rejilla puede convertirse en un grafo.
- La planificación utiliza estados y movimientos válidos.
- La percepción puede utilizar grafos de escena.
- La manipulación utiliza configuraciones, agarres y acciones.
- Las tareas pueden formar DAG o máquinas de estados con ciclos.
- SLAM utiliza poses y mediciones.
- Los cierres de bucle añaden restricciones útiles.
- Los grafos de factores representan variables y factores.
- Los sistemas multi-robot utilizan grafos de comunicación y asignación.
- Los grafos semánticos añaden significado al entorno.
- ROS 2 puede analizarse mediante un grafo de computación.
- Un robot real utiliza varios grafos simultáneamente.
- La elección del modelo precede a la elección del algoritmo.
- Una ruta topológica no es todavía una trayectoria ejecutable.
- Un algoritmo correcto no compensa un modelo incorrecto.

---

### 4.1.53. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.1. Qué es un grafo y por qué es útil](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#11-qué-es-un-grafo-y-por-qué-es-útil) | Introduce entidades y relaciones |
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Define vértices, aristas, pesos y grados |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Permite elegir la estructura adecuada |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta rutas y conectividad |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Permite implementar los modelos robóticos |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Se aplica a rutas de coste mínimo |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Se aplica a planificación informada |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Modela dependencias entre tareas |
| [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos) | Ayuda en asignación y capacidad |
| [3.10. Centralidad, PageRank y comunidades](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-centralidad-pagerank-y-comunidades) | Analiza lugares, enlaces y grupos |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Desarrolla mapas topológicos y rutas |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Desarrolla estados y transiciones |
| [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos) | Profundiza en comportamiento robótico |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Desarrolla la optimización de poses |
| [6.5. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#65-slam-multi-robot) | Combina submapas, robots y comunicación |

---

### 4.1.54. Siguiente lectura recomendada

Después de comprender por qué los grafos son importantes en robótica, las siguientes lecturas recomendadas son:

1. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para estudiar cómo representar lugares, conexiones y rutas.

2. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento)  
   Para transformar configuraciones y movimientos en un problema de búsqueda.

3. [5.1. Máquinas de estados y grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-máquinas-de-estados-y-grafos)  
   Para representar comportamiento, eventos y transiciones.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam)  
   Para estudiar cómo las mediciones forman un problema de optimización.

> **Idea de continuidad:**  
> Este apartado ha mostrado que los grafos aparecen en muchas capas de un robot. El siguiente apartado se centrará en uno de sus usos más directos: representar lugares y calcular rutas de navegación.

---

<a id="4-2-grafos-para-navegacion"></a>

## 4.2. Grafos para navegación

Los grafos proporcionan una forma natural de representar los lugares por los que puede desplazarse un robot y las conexiones que existen entre ellos. En este modelo, los **vértices** representan lugares, zonas o posiciones relevantes, mientras que las **aristas** representan desplazamientos que el robot puede realizar.

La utilidad del grafo no está únicamente en dibujar el entorno. Una vez construido, permite comprobar qué lugares son accesibles, comparar rutas, asignar costes a los movimientos, evitar zonas bloqueadas y calcular un camino desde una posición inicial hasta un objetivo.

```mermaid
flowchart LR
    A["4.2. Grafos para navegación"]
    B["Representación del entorno"]
    C["Costes y rutas"]
    D["Dijkstra y A*"]
    E["Obstáculos y replanificación"]
    F["ROS 2, Nav2 y Gazebo"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#425-del-entorno-real-al-grafo"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#429-grafos-ponderados-y-costes"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4221-dijkstra-aplicado-a-navegación"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4226-obstáculos-y-aristas-bloqueadas"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4238-integración-con-ros-2-y-nav2"
```

### 4.2.1. Idea central

Un robot móvil necesita responder continuamente a preguntas como:

- ¿dónde estoy dentro del entorno?;
- ¿a qué lugares puedo llegar desde aquí?;
- ¿qué caminos están disponibles?;
- ¿cuál es la mejor ruta hasta el objetivo?;
- ¿qué debe hacerse si aparece un obstáculo o cambia el coste de una zona?

Un grafo transforma estas preguntas físicas en un problema matemático de conectividad y búsqueda de caminos.

La correspondencia básica es:

| Elemento del entorno | Elemento del grafo |
|---|---|
| Habitación, cruce, pasillo, zona o posición | Vértice |
| Camino transitable entre dos lugares | Arista |
| Distancia, tiempo, energía o riesgo | Peso de la arista |
| Posición actual del robot | Vértice de origen |
| Lugar al que debe llegar | Vértice objetivo |
| Secuencia de desplazamientos | Camino dentro del grafo |

### 4.2.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. representar un entorno sencillo mediante vértices y aristas;
2. distinguir entre un mapa topológico y un mapa métrico;
3. decidir cuándo una arista debe ser dirigida o no dirigida;
4. asignar costes a los desplazamientos;
5. interpretar una ruta como un camino dentro del grafo;
6. comprender cómo Dijkstra y A* calculan rutas;
7. entender cómo se bloquean caminos y se vuelve a planificar;
8. relacionar este modelo con ROS 2, Nav2, Gazebo y los robots móviles.

### 4.2.3. Navegar no es solamente moverse

La navegación robótica combina varios problemas diferentes:

- **localización:** estimar dónde se encuentra el robot;
- **representación del entorno:** disponer de un mapa utilizable;
- **planificación global:** decidir por qué zonas debe pasar;
- **planificación local:** calcular movimientos inmediatos y evitar obstáculos cercanos;
- **control:** ejecutar velocidades y giros;
- **replanificación:** modificar la ruta cuando el entorno cambia.

El grafo se utiliza principalmente para representar la conectividad del entorno y calcular rutas. No sustituye por sí solo a los sensores, al sistema de localización ni al controlador de movimiento.

### 4.2.4. Formulación matemática básica

Un grafo de navegación puede escribirse como:

\[
G=(V,E)
\]

donde:

- \(V\) es el conjunto de vértices o lugares;
- \(E\) es el conjunto de aristas o conexiones transitables.

Si el grafo es ponderado, cada arista tiene asociado un coste:

\[
w(u,v)
\]

que indica el coste de desplazarse desde el vértice \(u\) hasta el vértice \(v\).

### 4.2.5. Del entorno real al grafo

Construir un grafo implica seleccionar qué partes del entorno son importantes para la tarea. No es necesario representar cada centímetro del suelo como un vértice si el robot solamente necesita razonar sobre lugares significativos.

Por ejemplo, en una vivienda pueden elegirse como vértices:

- Entrada;
- Pasillo;
- Cocina;
- Salón;
- Habitación;
- Zona de carga.

Después se añaden aristas únicamente entre lugares conectados por un paso transitable.

```text
Entrada ─── Pasillo ─── Cocina
                │
                ├────── Salón ─── Habitación
                │
                └────── Zona de carga
```

Este modelo no pretende reproducir toda la geometría de la vivienda. Su objetivo es expresar **qué lugares están conectados**.

### 4.2.6. Qué representa un vértice

Un vértice puede representar distintos niveles de detalle:

- una habitación completa;
- una zona de un almacén;
- una intersección entre pasillos;
- una puerta;
- una estación de carga;
- una posición segura de espera;
- un punto de paso o *waypoint*;
- una celda libre de una cuadrícula.

La elección depende del problema. En un mapa topológico, los vértices suelen ser lugares significativos. En una cuadrícula, cada celda transitable puede considerarse un vértice.

### 4.2.7. Información asociada a los vértices

Además de un nombre, cada vértice puede almacenar atributos útiles:

- coordenadas aproximadas;
- tipo de lugar;
- planta o nivel del edificio;
- capacidad de la zona;
- presencia de una estación de carga;
- restricciones de acceso;
- prioridad;
- estado libre, ocupado o reservado;
- identificadores utilizados por el sistema robótico.

Por ejemplo:

```text
Vértice: Zona_carga
Tipo: estación de carga
Posición aproximada: (8.2, 3.5)
Acceso permitido: sí
Capacidad: 1 robot
```

El vértice sigue representando un lugar, pero sus atributos permiten tomar decisiones más completas.

### 4.2.8. Qué representa una arista

Una arista indica que existe una transición válida entre dos vértices. En navegación, esto suele significar que el robot puede desplazarse entre dos lugares sin atravesar paredes ni zonas prohibidas.

Una arista puede representar:

- un pasillo;
- una puerta;
- una rampa;
- un tramo de carretera;
- un ascensor;
- una transición entre dos puntos de paso;
- un movimiento entre dos celdas vecinas.

La existencia de una arista no significa que el desplazamiento sea siempre conveniente. Para expresar su dificultad se utilizan pesos y atributos.

### 4.2.9. Grafos ponderados y costes

En un grafo ponderado, cada arista tiene un coste. El valor más sencillo es la distancia, pero no es la única posibilidad.

El peso puede representar:

- metros recorridos;
- tiempo estimado;
- consumo energético;
- dificultad del terreno;
- riesgo de colisión;
- congestión;
- probabilidad de bloqueo;
- calidad de la comunicación;
- combinación de varios criterios.

Ejemplo:

```text
Pasillo ── 4 m ── Cocina
Pasillo ── 7 m ── Taller
Pasillo ── 5 m ── Almacén
```

Si el objetivo es minimizar distancia, el peso puede ser directamente el número de metros. Si se desea reducir tiempo o riesgo, el peso deberá representar esas magnitudes.

### 4.2.10. Información asociada a las aristas

Una arista puede contener más información que un único peso:

```text
Origen: Pasillo_A
Destino: Pasillo_B
Distancia: 6 m
Tiempo estimado: 12 s
Anchura: 1,4 m
Sentido: bidireccional
Estado: libre
Riesgo: bajo
```

Estos atributos permiten adaptar el grafo a las características reales del robot. Un camino puede ser transitable para un robot pequeño y no serlo para otro más ancho.

### 4.2.11. Grafo no dirigido

Un grafo no dirigido se utiliza cuando una conexión puede recorrerse en ambos sentidos con condiciones equivalentes.

```text
Cocina ───── Pasillo
```

La arista expresa simultáneamente:

```text
Cocina → Pasillo
Pasillo → Cocina
```

Este modelo resulta adecuado para muchos pasillos y puertas convencionales.

### 4.2.12. Grafo dirigido

Un grafo dirigido se utiliza cuando el sentido importa.

Ejemplos:

- una puerta que solamente permite avanzar en una dirección;
- un pasillo de sentido único;
- una rampa que el robot puede bajar pero no subir;
- un ascensor cuya transición depende del estado;
- una zona de trabajo con entrada y salida separadas.

```text
Zona A ─────▶ Zona B
```

En este caso, que exista la transición \(A\rightarrow B\) no implica que exista \(B\rightarrow A\).

También pueden existir dos aristas con costes distintos:

```text
A ── 4 ──▶ B
A ◀── 7 ── B
```

El recorrido inverso puede ser más lento o consumir más energía.

### 4.2.13. Mapa topológico

Un mapa topológico describe lugares y conectividad, pero no necesita reproducir con exactitud la geometría del entorno.

En él interesa saber:

- qué lugares existen;
- qué lugares están conectados;
- qué transiciones son posibles;
- qué coste tiene cada transición.

Ventajas:

- representación compacta;
- interpretación sencilla;
- planificación rápida entre zonas;
- facilidad para incluir información semántica;
- utilidad en edificios, almacenes y entornos estructurados.

Limitación principal: no describe por sí solo la forma exacta de paredes, obstáculos y espacios libres.

### 4.2.14. Mapa métrico

Un mapa métrico conserva información geométrica sobre el entorno. Puede representar coordenadas, distancias, obstáculos y espacio libre.

Ejemplos habituales:

- mapa de ocupación;
- cuadrícula de costes;
- nube de puntos;
- mapa basado en características;
- representación geométrica de paredes y obstáculos.

Un mapa métrico permite calcular movimientos precisos, pero normalmente contiene mucha más información que un mapa topológico.

### 4.2.15. Relación entre mapa métrico y mapa topológico

Ambas representaciones no son excluyentes. Un sistema puede utilizar:

- un mapa topológico para decidir por qué habitaciones o pasillos debe pasar;
- un mapa métrico para desplazarse con precisión dentro de cada zona.

```text
Plan topológico:
Entrada → Pasillo → Almacén → Carga

Plan métrico:
secuencia precisa de posiciones dentro del pasillo y del almacén
```

Esta combinación permite separar una decisión de alto nivel —qué zonas visitar— de una decisión geométrica —cómo atravesarlas sin colisionar—.

### 4.2.16. Una cuadrícula también es un grafo

Un mapa dividido en celdas puede interpretarse como un grafo:

- cada celda libre es un vértice;
- dos celdas vecinas están conectadas por una arista;
- una celda ocupada no se incluye o se marca como bloqueada;
- el coste de una arista representa el coste de pasar de una celda a otra.

En una cuadrícula con conectividad de cuatro vecinos, el robot puede moverse arriba, abajo, izquierda o derecha. Con conectividad de ocho vecinos también puede desplazarse en diagonal.

Esta interpretación permite aplicar algoritmos de grafos, especialmente A*, sobre mapas de ocupación o mapas de costes.

### 4.2.17. Ejemplo conceptual: navegación en una vivienda

Supongamos el siguiente mapa topológico:

```text
Entrada ──4── Pasillo ──3── Cocina
                    │
                    5
                    │
                  Salón ──2── Habitación
                    │
                    4
                    │
                Zona de carga
```

Los vértices representan lugares y los números representan distancias aproximadas.

Si el robot está en la Entrada y debe llegar a la Habitación, una ruta posible es:

```text
Entrada → Pasillo → Salón → Habitación
```

Su coste sería:

\[
4+5+2=11
\]

### 4.2.18. Ejemplo conceptual: navegación en un almacén

En un almacén, los vértices pueden representar:

- zona de recepción;
- cruces de pasillos;
- estanterías;
- estaciones de preparación;
- zona de descarga;
- estaciones de carga de baterías.

Las aristas representan pasillos transitables. Sus pesos pueden combinar distancia, congestión y prioridad.

Un robot que transporta una carga puede necesitar una ruta diferente de un robot vacío si algunos pasillos tienen restricciones de anchura o peso.

### 4.2.19. Vértice de origen y vértice objetivo

Para calcular una ruta deben definirse:

- un vértice de origen \(s\), que representa la posición inicial;
- un vértice objetivo \(t\), que representa el destino.

El problema consiste en encontrar un camino:

\[
P=(v_0,v_1,\dots,v_k)
\]

con:

\[
v_0=s
\]

\[
v_k=t
\]

Cada par consecutivo \((v_i,v_{i+1})\) debe estar conectado por una arista válida.

### 4.2.20. Coste total de una ruta

Si una ruta contiene varias aristas, su coste total es la suma de sus pesos:

\[
C(P)=\sum_{i=0}^{k-1} w(v_i,v_{i+1})
\]

Por ejemplo:

```text
Entrada → Pasillo: 4
Pasillo → Almacén: 5
Almacén → Carga: 3
```

Entonces:

\[
C(P)=4+5+3=12
\]

El algoritmo de caminos mínimos intenta encontrar, entre todas las rutas válidas, la que tenga menor coste total.

### 4.2.21. Dijkstra aplicado a navegación

[Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) encuentra caminos mínimos en grafos con pesos no negativos.

En navegación puede utilizarse cuando:

- se conoce el grafo completo;
- las aristas tienen costes no negativos;
- se desea garantizar el camino de coste mínimo;
- no se dispone de una heurística hacia el objetivo o no se quiere utilizar.

Dijkstra expande progresivamente los vértices de menor distancia acumulada desde el origen. Puede explorar zonas que no apuntan directamente al objetivo, pero garantiza la solución óptima bajo sus condiciones de aplicación.

### 4.2.22. A* aplicado a navegación

[A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) combina:

- el coste acumulado desde el origen;
- una estimación del coste restante hasta el objetivo.

Para cada vértice \(n\), utiliza:

\[
f(n)=g(n)+h(n)
\]

donde:

- \(g(n)\) es el coste conocido desde el origen hasta \(n\);
- \(h(n)\) es la heurística que estima el coste desde \(n\) hasta el objetivo;
- \(f(n)\) es el coste estimado total de una ruta que pasa por \(n\).

La heurística permite orientar la búsqueda hacia el destino y evitar explorar innecesariamente regiones alejadas.

### 4.2.23. Qué es una heurística

Una heurística es una estimación del coste que falta para llegar al objetivo.

En un entorno con coordenadas conocidas pueden utilizarse, por ejemplo:

- distancia euclídea;
- distancia Manhattan;
- distancia diagonal;
- una estimación temporal;
- una estimación energética.

La heurística no representa el coste ya recorrido. Solamente intenta anticipar cuánto podría faltar.

Para que A* mantenga determinadas garantías de optimalidad, la heurística debe elegirse de forma coherente con el coste real del movimiento.

### 4.2.24. Dijkstra frente a A*

| Aspecto | Dijkstra | A* |
|---|---|---|
| Usa coste acumulado | Sí | Sí |
| Usa heurística | No | Sí |
| Se dirige hacia el objetivo | No necesariamente | Sí |
| Garantiza camino mínimo | Sí, con pesos no negativos | Sí, bajo condiciones apropiadas de la heurística |
| Uso típico | Grafos generales y comparación de distancias | Navegación hacia un objetivo concreto |

A* no es automáticamente mejor en todos los casos. Su ventaja depende de que exista una heurística útil y bien elegida.

### 4.2.25. La ruta más corta no siempre es la mejor ruta

La ruta de menor distancia puede atravesar una zona estrecha, congestionada o peligrosa. Por eso, el coste debe reflejar lo que realmente se desea optimizar.

Una función de coste podría combinar varios términos:

\[
w(u,v)=\alpha d(u,v)+\beta t(u,v)+\gamma r(u,v)+\delta e(u,v)
\]

donde:

- \(d\) es distancia;
- \(t\) es tiempo;
- \(r\) es riesgo;
- \(e\) es energía;
- \(\alpha,\beta,\gamma,\delta\) controlan la importancia de cada criterio.

Esto permite que una ruta algo más larga sea preferible si resulta más segura o consume menos energía.

### 4.2.26. Obstáculos y aristas bloqueadas

Si un camino deja de ser transitable, la arista correspondiente puede:

- eliminarse temporalmente;
- marcarse como bloqueada;
- recibir un coste muy alto;
- quedar condicionada al estado de una puerta o mecanismo.

Ejemplo:

```text
Pasillo ──X── Almacén
```

Si esa conexión está bloqueada, cualquier ruta que dependiera de ella deja de ser válida. El planificador debe buscar una alternativa.

### 4.2.27. Actualización dinámica de costes

No siempre es necesario eliminar una arista. También puede actualizarse su coste.

Ejemplos:

- un pasillo con personas recibe mayor coste;
- una zona mojada se considera más arriesgada;
- una puerta abierta reduce el tiempo esperado;
- una ruta congestionada recibe una penalización;
- una zona con mala comunicación se evita si la misión requiere conexión continua.

El grafo puede mantener la misma estructura mientras cambian sus pesos.

### 4.2.28. Replanificación

La replanificación consiste en volver a calcular la ruta cuando cambia la información disponible.

El proceso general es:

1. calcular una ruta inicial;
2. comenzar a seguirla;
3. detectar un cambio en el entorno;
4. modificar aristas o costes;
5. calcular una nueva ruta desde la posición actual;
6. continuar hacia el objetivo.

```text
Ruta inicial:
A → B → C → D

C queda bloqueado:
A → B → E → F → D
```

La nueva ruta no tiene por qué comenzar en el origen original. Debe partir de la posición actual del robot.

### 4.2.29. Obstáculos estáticos y dinámicos

Un obstáculo estático permanece en una posición relativamente estable, como una pared o una estantería fija. Normalmente ya forma parte del mapa.

Un obstáculo dinámico puede aparecer, desaparecer o desplazarse:

- una persona;
- otro robot;
- una carretilla;
- una caja colocada temporalmente;
- una puerta que se abre y se cierra.

Los obstáculos dinámicos suelen requerir actualizaciones frecuentes del mapa local y, cuando afectan a la ruta global, una replanificación.

### 4.2.30. Plan global y plan local

En un sistema robótico resulta útil distinguir dos niveles:

**Plan global**

- conecta la posición actual con el objetivo;
- utiliza una visión amplia del mapa;
- decide por qué zonas debe pasar el robot;
- puede representarse como una ruta dentro de un grafo o una cuadrícula de costes.

**Plan local**

- decide los movimientos inmediatos;
- reacciona a obstáculos cercanos;
- respeta las limitaciones cinemáticas y dinámicas;
- genera órdenes que el controlador puede ejecutar.

El plan global indica **por dónde ir**. El plan local decide **cómo avanzar ahora**.

### 4.2.31. Camino, trayectoria y control

Estos términos no deben confundirse:

- **camino o ruta:** secuencia geométrica o topológica desde origen hasta destino;
- **trayectoria:** camino acompañado de información temporal, velocidades o aceleraciones;
- **control:** órdenes enviadas a los actuadores para seguir la trayectoria.

Un algoritmo de grafos puede devolver una ruta correcta, pero todavía es necesario transformarla en movimientos realizables por el robot.

### 4.2.32. El robot debe saber dónde está

Para seleccionar el vértice de origen o la celda actual, el robot necesita un sistema de localización.

La posición puede obtenerse mediante:

- odometría;
- LiDAR;
- cámaras;
- GNSS en exteriores;
- balizas;
- localización sobre un mapa;
- SLAM.

Si la localización es incorrecta, el planificador puede comenzar desde un lugar equivocado o interpretar mal los obstáculos.

Por tanto, navegación y localización están relacionadas, aunque sean problemas distintos.

### 4.2.33. Conectividad del grafo

Antes de calcular una ruta conviene comprobar si origen y destino pertenecen a la misma componente conexa.

Si no existe ningún camino entre ambos, ningún algoritmo de caminos mínimos podrá inventarlo.

```text
Componente 1: A ─ B ─ C

Componente 2: D ─ E
```

No existe una ruta entre \(A\) y \(E\) mientras no se añada una conexión entre las dos componentes.

### 4.2.34. Zonas inaccesibles y objetivos imposibles

Un objetivo puede ser inalcanzable porque:

- pertenece a otra componente;
- todas sus aristas están bloqueadas;
- el robot no cabe por las conexiones disponibles;
- una restricción de sentido impide llegar;
- el coste máximo permitido se supera;
- la batería disponible no es suficiente.

El sistema debe detectar este caso y comunicar que no existe una ruta válida, en lugar de devolver una ruta incompleta como si fuera correcta.

### 4.2.35. Grafos jerárquicos

En entornos grandes puede utilizarse una jerarquía:

```text
Nivel 1: edificios
Nivel 2: plantas
Nivel 3: habitaciones y pasillos
Nivel 4: posiciones o celdas locales
```

El robot puede calcular primero una ruta de alto nivel y después resolver cada tramo con mayor detalle.

Esta estrategia reduce el tamaño del problema y facilita el razonamiento semántico.

### 4.2.36. Navegación con varios robots

Cuando varios robots comparten el entorno, el grafo puede incluir:

- reservas temporales de aristas;
- zonas ocupadas;
- prioridades;
- sentidos de circulación;
- costes de congestión;
- restricciones para evitar que dos robots entren simultáneamente en un paso estrecho.

En este caso, encontrar individualmente el camino más corto para cada robot no garantiza una solución segura para el conjunto. También es necesario coordinar tiempos y recursos compartidos.

### 4.2.37. Navegación topológica y navegación basada en cuadrículas

| Representación | Vértices | Aristas | Uso principal |
|---|---|---|---|
| Grafo topológico | Lugares significativos | Conexiones entre lugares | Decisiones de alto nivel |
| Cuadrícula | Celdas transitables | Movimientos entre celdas vecinas | Planificación geométrica detallada |
| Grafo jerárquico | Zonas a distintos niveles | Transiciones entre niveles y zonas | Entornos grandes |

Un sistema puede combinar las tres representaciones dependiendo de la escala del problema.

### 4.2.38. Integración con ROS 2 y Nav2

En un sistema basado en ROS 2, la navegación suele organizarse mediante componentes que gestionan:

- mapas;
- transformaciones entre sistemas de referencia;
- localización;
- mapas de costes;
- planificación global;
- planificación local;
- seguimiento del objetivo;
- recuperación ante fallos.

Nav2 proporciona una arquitectura para integrar muchos de estos elementos. Aunque no todos sus componentes utilizan un grafo topológico explícito, la planificación sobre una cuadrícula de costes puede interpretarse como una búsqueda sobre un grafo de celdas conectadas.

También es posible situar un grafo topológico por encima del planificador métrico: primero se eligen las zonas y después se calcula el movimiento preciso entre ellas.

### 4.2.39. Relación con Gazebo

Gazebo permite simular un robot móvil dentro de un entorno con paredes, pasillos, puertas y obstáculos.

Una práctica habitual consiste en:

1. crear el entorno simulado;
2. disponer de un mapa o generarlo;
3. localizar el robot;
4. seleccionar un objetivo;
5. calcular una ruta;
6. ejecutar el movimiento;
7. introducir un obstáculo y observar la replanificación.

La simulación permite comprobar si el modelo del grafo representa correctamente la conectividad real del entorno.

### 4.2.40. Errores comunes

#### Confundir el dibujo con el grafo

La posición visual de los vértices no determina por sí sola la distancia real. El coste está almacenado en las aristas.

#### Conectar lugares que no son realmente transitables

Dos zonas cercanas geométricamente pueden estar separadas por una pared.

#### Usar siempre distancia como coste

La ruta más corta puede no ser la más rápida, segura o eficiente.

#### Ignorar el sentido de las conexiones

Una transición válida en un sentido puede no ser válida en el sentido contrario.

#### No comprobar la conectividad

Si origen y destino están desconectados, no existe solución.

#### Considerar fija una ruta en un entorno dinámico

Cuando cambian obstáculos o costes, la ruta debe validarse o calcularse de nuevo.

#### Confundir plan global con control

La secuencia de vértices no contiene necesariamente las velocidades y giros que debe ejecutar el robot.

### 4.2.41. Criterios para construir un buen grafo de navegación

Un grafo de navegación debería:

- incluir los lugares importantes para la misión;
- evitar vértices redundantes que no aporten decisiones;
- representar correctamente las conexiones transitables;
- conservar el sentido cuando sea relevante;
- utilizar costes coherentes con el objetivo;
- permitir actualizar bloqueos y pesos;
- incluir suficiente información para comprobar restricciones;
- mantener una correspondencia clara con el entorno real.

Un grafo demasiado simple puede omitir restricciones importantes. Uno excesivamente detallado puede aumentar el coste de planificación sin aportar ventajas.

### 4.2.42. Preguntas de comprobación

1. ¿Qué representarían los vértices en un mapa topológico de un almacén?
2. ¿Cuándo debería una conexión ser dirigida?
3. ¿Por qué la distancia no siempre es el mejor peso?
4. ¿Cómo puede representarse un pasillo bloqueado?
5. ¿Qué diferencia existe entre Dijkstra y A*?
6. ¿Por qué una cuadrícula puede considerarse un grafo?
7. ¿Qué diferencia existe entre el plan global y el plan local?
8. ¿Qué ocurre si el origen y el destino pertenecen a componentes distintas?
9. ¿Por qué la localización es necesaria para navegar?
10. ¿Cuándo debe realizarse una replanificación?

### 4.2.43. Ejemplo programado: navegación sobre un mapa de ocupación

El ejemplo práctico del apartado utiliza una cuadrícula de **15 filas por 25 columnas** con aspecto de pequeño almacén. La cuadrícula contiene estanterías, paredes, cajas y pasos alternativos.

La correspondencia con un grafo es directa:

| Elemento de la cuadrícula | Interpretación como grafo |
|---|---|
| Casilla libre | Vértice transitable |
| Casilla negra | Obstáculo; no se crea un vértice disponible |
| Vecindad norte, sur, este u oeste | Arista de coste unitario |
| Casilla inicial | Vértice de origen |
| Casilla objetivo | Vértice de destino |
| Secuencia de casillas | Camino calculado por A* |

No se permiten movimientos diagonales. Por tanto, desde una casilla libre el robot puede intentar desplazarse únicamente en cuatro direcciones:

```text
Norte: (-1, 0)
Sur:   (+1, 0)
Oeste: (0, -1)
Este:  (0, +1)
```

Cada movimiento válido tiene coste 1. La heurística utilizada es la distancia Manhattan:

\[
h(n)=|fila_n-fila_{objetivo}|+|columna_n-columna_{objetivo}|
\]

Esta heurística es adecuada porque coincide con los movimientos permitidos y no presupone desplazamientos diagonales.

La animación utiliza una codificación visual estable:

- **blanco:** casilla libre todavía no descubierta;
- **negro:** obstáculo estático;
- **amarillo:** casilla abierta o situada en la frontera de A*;
- **azul claro:** casilla explorada y cerrada;
- **morado:** casilla que A* está procesando en ese instante;
- **verde azulado:** ruta activa que debe seguir el robot;
- **gris:** ruta anterior que ha dejado de ser válida;
- **naranja:** posición actual del robot;
- **aspa roja:** obstáculo dinámico detectado durante la navegación.

### 4.2.44. Planificación, movimiento y replanificación del ejemplo

La demostración se divide en seis fases:

1. **Mapa:** se crea la cuadrícula y se convierte en un grafo de casillas libres.
2. **A* inicial:** se muestran progresivamente las casillas abiertas, cerradas y la casilla actual.
3. **Movimiento:** el robot recorre una parte de la primera ruta calculada.
4. **Obstáculo:** aparece un nuevo obstáculo en una casilla futura de la ruta.
5. **Replanificación:** se elimina esa casilla del grafo y A* vuelve a ejecutarse desde la posición actual del robot.
6. **Objetivo:** el robot sigue la ruta alternativa y alcanza el destino.

La replanificación no comienza desde el origen inicial. Comienza desde la casilla en la que se encuentra el robot cuando detecta el bloqueo.

Los resultados reproducibles del ejemplo son:

| Magnitud | Resultado |
|---|---:|
| Tamaño de la cuadrícula | 15 × 25 |
| Casillas libres / vértices | 247 |
| Obstáculos estáticos | 128 |
| Aristas de movimiento | 389 |
| Inicio | `(1, 1)` |
| Objetivo | `(13, 23)` |
| Ruta inicial | 34 movimientos |
| Casillas expandidas inicialmente | 169 |
| Posición al detectar el bloqueo | `(2, 9)` |
| Obstáculo dinámico | `(4, 10)` |
| Ruta replanificada desde la posición actual | 27 movimientos |
| Casillas expandidas al replanificar | 147 |
| Coste real total | 36 movimientos |
| Estados de la animación | 254 |

El coste real total es mayor que el coste previsto inicialmente porque el robot ya había recorrido parte de la primera ruta antes de detectar el obstáculo y tuvo que desviarse.

### 4.2.45. Código del apartado

El ejemplo completo se encuentra en el siguiente script del repositorio:

[Ver `02_navegacion_astar_replanificacion.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/02_navegacion_astar_replanificacion.py)

El script realiza cuatro tareas principales:

- crea el mapa de ocupación;
- convierte las casillas transitables en un grafo no dirigido;
- calcula la ruta inicial y la ruta replanificada mediante A*;
- valida e imprime las métricas de la demostración.

A continuación se reproducen las constantes y las funciones del script que construyen el grafo, ejecutan A*, preparan la replanificación y calculan o validan los resultados. No se incluye la llamada a `GraphAnimator`, ya que pertenece únicamente a la representación visual.

```python
FREE = 0
OBSTACLE = 1
MOVEMENTS = (
    (-1, 0),
    (1, 0),
    (0, -1),
    (0, 1),
)


def crear_mapa_ocupacion():
    """
    Crea un mapa de ocupación con aspecto de pequeño almacén.

    Convención:
    - 0: casilla libre y transitable;
    - 1: obstáculo estático.

    Las paredes verticales representan estanterías o divisiones. Sus huecos
    funcionan como pasos entre pasillos y permiten varias rutas alternativas.
    """

    rows = 15
    columns = 25

    occupancy_grid = [
        [FREE for _ in range(columns)]
        for _ in range(rows)
    ]

    # Borde exterior no transitable.
    for row in range(rows):
        occupancy_grid[row][0] = OBSTACLE
        occupancy_grid[row][columns - 1] = OBSTACLE

    for column in range(columns):
        occupancy_grid[0][column] = OBSTACLE
        occupancy_grid[rows - 1][column] = OBSTACLE

    # Estanterías verticales con pasos alternos.
    for row in range(1, 13):
        if row not in {2, 7, 11}:
            occupancy_grid[row][5] = OBSTACLE

    for row in range(2, 14):
        if row not in {4, 9, 12}:
            occupancy_grid[row][10] = OBSTACLE

    for row in range(1, 13):
        if row not in {3, 8, 11}:
            occupancy_grid[row][15] = OBSTACLE

    for row in range(2, 14):
        if row not in {5, 10, 13}:
            occupancy_grid[row][20] = OBSTACLE

    # Obstáculos horizontales cortos que obligan a rodear algunas zonas.
    for column in range(6, 10):
        if column != 8:
            occupancy_grid[5][column] = OBSTACLE

    for column in range(11, 15):
        if column != 13:
            occupancy_grid[10][column] = OBSTACLE

    # Cajas y zonas ocupadas adicionales.
    occupied_cells = {
        (2, 2),
        (2, 3),
        (3, 3),
        (12, 2),
        (11, 3),
        (6, 18),
        (7, 18),
        (8, 18),
        (3, 22),
        (4, 22),
    }

    for row, column in occupied_cells:
        occupancy_grid[row][column] = OBSTACLE

    start = (1, 1)
    goal = (13, 23)

    occupancy_grid[start[0]][start[1]] = FREE
    occupancy_grid[goal[0]][goal[1]] = FREE

    return occupancy_grid, start, goal


def crear_grafo_desde_grid(occupancy_grid):
    """
    Convierte el mapa de ocupación en un grafo no dirigido.

    - Cada casilla libre se convierte en un vértice ``(fila, columna)``.
    - Dos vértices se conectan si sus casillas son adyacentes en vertical u
      horizontal.
    - Cada movimiento tiene coste unitario.
    """

    graph = nx.Graph()
    rows = len(occupancy_grid)
    columns = len(occupancy_grid[0])

    for row in range(rows):
        for column in range(columns):
            if occupancy_grid[row][column] == FREE:
                graph.add_node((row, column))

    for row, column in list(graph.nodes()):
        for row_delta, column_delta in MOVEMENTS:
            neighbor = (
                row + row_delta,
                column + column_delta,
            )

            if neighbor in graph:
                graph.add_edge(
                    (row, column),
                    neighbor,
                    weight=1,
                )

    return graph


def heuristica_manhattan(cell, goal):
    """Calcula la distancia Manhattan entre dos casillas."""

    return (
        abs(cell[0] - goal[0])
        + abs(cell[1] - goal[1])
    )


def reconstruir_camino(predecessors, goal):
    """Reconstruye un camino siguiendo los predecesores de A*."""

    path = [goal]
    current = goal

    while current in predecessors:
        current = predecessors[current]
        path.append(current)

    path.reverse()
    return path


def obtener_vecinos_ordenados(graph, node):
    """
    Devuelve los vecinos en orden estable para que la demo sea reproducible.
    """

    return sorted(graph.neighbors(node))


def calcular_ruta_astar(graph, start, goal):
    """
    Ejecuta A* sin registrar estados.

    Se utiliza para comprobar candidatos a obstáculo dinámico antes de crear
    la secuencia visual definitiva.
    """

    if start not in graph or goal not in graph:
        return None

    priority_queue = []
    insertion_order = 0

    g_scores = {start: 0}
    predecessors = {}
    closed_nodes = set()

    heappush(
        priority_queue,
        (
            heuristica_manhattan(start, goal),
            insertion_order,
            start,
        ),
    )

    while priority_queue:
        f_value, _, current = heappop(priority_queue)

        if current in closed_nodes:
            continue

        expected_f = (
            g_scores[current]
            + heuristica_manhattan(current, goal)
        )

        if f_value != expected_f:
            continue

        if current == goal:
            return reconstruir_camino(predecessors, goal)

        closed_nodes.add(current)

        for neighbor in obtener_vecinos_ordenados(graph, current):
            if neighbor in closed_nodes:
                continue

            candidate_g = g_scores[current] + graph[current][neighbor]["weight"]

            if candidate_g < g_scores.get(neighbor, float("inf")):
                g_scores[neighbor] = candidate_g
                predecessors[neighbor] = current
                insertion_order += 1

                candidate_f = (
                    candidate_g
                    + heuristica_manhattan(neighbor, goal)
                )

                heappush(
                    priority_queue,
                    (
                        candidate_f,
                        insertion_order,
                        neighbor,
                    ),
                )

    return None


def crear_estado_busqueda(
    phase,
    current,
    open_nodes,
    closed_nodes,
    g_scores,
    goal,
    expanded_count,
    message,
):
    """Crea una copia independiente de un estado visual de A*."""

    if current is None:
        current_g = "—"
        current_h = "—"
        current_f = "—"
    else:
        current_g = g_scores.get(current, "—")
        current_h = heuristica_manhattan(current, goal)
        current_f = current_g + current_h

    return {
        "phase": phase,
        "current": current,
        "open_nodes": set(open_nodes),
        "closed_nodes": set(closed_nodes),
        "current_g": current_g,
        "current_h": current_h,
        "current_f": current_f,
        "expanded_count": expanded_count,
        "active_path": [],
        "previous_path": [],
        "traversed_path": [],
        "dynamic_obstacle": None,
        "robot": None,
        "message": message,
    }


def ejecutar_astar_animado(
    graph,
    start,
    goal,
    phase,
    state_stride=2,
):
    """
    Ejecuta A* y registra estados adecuados para la animación.

    Se conserva un estado cada ``state_stride`` expansiones para que la
    animación sea fluida sin generar cientos de imágenes casi idénticas.
    """

    if start not in graph:
        raise ValueError("La casilla inicial no pertenece al grafo.")

    if goal not in graph:
        raise ValueError("La casilla objetivo no pertenece al grafo.")

    priority_queue = []
    insertion_order = 0

    g_scores = {start: 0}
    predecessors = {}
    open_nodes = {start}
    closed_nodes = set()
    states = []
    expanded_count = 0

    heappush(
        priority_queue,
        (
            heuristica_manhattan(start, goal),
            insertion_order,
            start,
        ),
    )

    states.append(
        crear_estado_busqueda(
            phase=phase,
            current=None,
            open_nodes=open_nodes,
            closed_nodes=closed_nodes,
            g_scores=g_scores,
            goal=goal,
            expanded_count=expanded_count,
            message=(
                f"A* comienza en {start}. La prioridad es f(n)=g(n)+h(n)."
            ),
        )
    )

    while priority_queue:
        f_value, _, current = heappop(priority_queue)

        if current in closed_nodes:
            continue

        expected_f = (
            g_scores[current]
            + heuristica_manhattan(current, goal)
        )

        if f_value != expected_f:
            continue

        open_nodes.discard(current)

        if current == goal:
            path = reconstruir_camino(predecessors, goal)

            final_state = crear_estado_busqueda(
                phase=phase,
                current=current,
                open_nodes=open_nodes,
                closed_nodes=closed_nodes,
                g_scores=g_scores,
                goal=goal,
                expanded_count=expanded_count,
                message=(
                    f"A* alcanza el objetivo y reconstruye una ruta de "
                    f"{len(path) - 1} movimientos."
                ),
            )
            final_state["active_path"] = list(path)
            states.append(final_state)

            return {
                "path": path,
                "states": states,
                "expanded_count": expanded_count,
                "closed_nodes": set(closed_nodes),
                "open_nodes": set(open_nodes),
                "g_scores": dict(g_scores),
            }

        closed_nodes.add(current)
        expanded_count += 1

        for neighbor in obtener_vecinos_ordenados(graph, current):
            if neighbor in closed_nodes:
                continue

            edge_cost = graph[current][neighbor].get("weight", 1)
            candidate_g = g_scores[current] + edge_cost

            if candidate_g < g_scores.get(neighbor, float("inf")):
                g_scores[neighbor] = candidate_g
                predecessors[neighbor] = current
                open_nodes.add(neighbor)
                insertion_order += 1

                candidate_f = (
                    candidate_g
                    + heuristica_manhattan(neighbor, goal)
                )

                heappush(
                    priority_queue,
                    (
                        candidate_f,
                        insertion_order,
                        neighbor,
                    ),
                )

        if (
            expanded_count == 1
            or expanded_count % state_stride == 0
        ):
            states.append(
                crear_estado_busqueda(
                    phase=phase,
                    current=current,
                    open_nodes=open_nodes,
                    closed_nodes=closed_nodes,
                    g_scores=g_scores,
                    goal=goal,
                    expanded_count=expanded_count,
                    message=(
                        f"Se expande {current}: g={g_scores[current]}, "
                        f"h={heuristica_manhattan(current, goal)} y "
                        f"f={expected_f}."
                    ),
                )
            )

    raise nx.NetworkXNoPath(
        f"No existe una ruta entre {start} y {goal}."
    )


def seleccionar_obstaculo_dinamico(
    graph,
    initial_path,
    travelled_steps,
    goal,
):
    """
    Selecciona una casilla futura de la ruta cuya ocupación obligue a desviar
    al robot, pero sin dejar el objetivo inaccesible.
    """

    robot_position = initial_path[travelled_steps]
    initial_cost = len(initial_path) - 1

    candidate_cells = initial_path[
        travelled_steps + 3:
        -3
    ]

    for candidate in candidate_cells:
        blocked_graph = graph.copy()
        blocked_graph.remove_node(candidate)

        alternative_path = calcular_ruta_astar(
            blocked_graph,
            robot_position,
            goal,
        )

        if alternative_path is None:
            continue

        total_cost = travelled_steps + len(alternative_path) - 1

        if total_cost > initial_cost:
            return candidate, robot_position

    raise RuntimeError(
        "No se encontró un obstáculo dinámico que produjera una "
        "replanificación válida."
    )


def copiar_estado(state):
    """Copia las estructuras mutables de un estado de animación."""

    copied = dict(state)

    for key in (
        "open_nodes",
        "closed_nodes",
    ):
        copied[key] = set(state.get(key, set()))

    for key in (
        "active_path",
        "previous_path",
        "traversed_path",
    ):
        copied[key] = list(state.get(key, []))

    return copied


def repetir_estado(states, state, repetitions):
    """Añade varias copias de un estado para crear una pausa visual."""

    for _ in range(repetitions):
        states.append(copiar_estado(state))


def completar_metricas_estado(
    state,
    graph,
    initial_path,
    replanned_path,
    travelled_cost,
    total_travel_cost,
):
    """Añade métricas comunes a un estado ya construido."""

    state["graph_nodes"] = graph.number_of_nodes()
    state["graph_edges"] = graph.number_of_edges()
    state["initial_path_cost"] = len(initial_path) - 1
    state["replanned_path_cost"] = len(replanned_path) - 1
    state["travelled_cost"] = travelled_cost
    state["total_travel_cost"] = total_travel_cost

    return state


def crear_estados_navegacion(
    graph,
    start,
    goal,
    travelled_steps=9,
):
    """
    Construye toda la demostración:

    1. planificación inicial;
    2. movimiento parcial;
    3. aparición de un obstáculo;
    4. replanificación;
    5. llegada al objetivo.
    """

    initial_result = ejecutar_astar_animado(
        graph=graph,
        start=start,
        goal=goal,
        phase="initial_search",
        state_stride=2,
    )
    initial_path = initial_result["path"]

    dynamic_obstacle, robot_position = seleccionar_obstaculo_dinamico(
        graph=graph,
        initial_path=initial_path,
        travelled_steps=travelled_steps,
        goal=goal,
    )

    replanning_graph = graph.copy()
    replanning_graph.remove_node(dynamic_obstacle)

    replanning_result = ejecutar_astar_animado(
        graph=replanning_graph,
        start=robot_position,
        goal=goal,
        phase="replanning",
        state_stride=2,
    )
    replanned_path = replanning_result["path"]

    total_travel_cost = (
        travelled_steps
        + len(replanned_path)
        - 1
    )

    states = []

    map_state = {
        "phase": "map",
        "current": None,
        "open_nodes": set(),
        "closed_nodes": set(),
        "current_g": "—",
        "current_h": "—",
        "current_f": "—",
        "expanded_count": 0,
        "active_path": [],
        "previous_path": [],
        "traversed_path": [],
        "dynamic_obstacle": None,
        "robot": start,
        "message": (
            "El mapa de ocupación se convierte en un grafo de casillas "
            "libres conectadas en cuatro direcciones."
        ),
    }
    completar_metricas_estado(
        map_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=0,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, map_state, 8)

    for state in initial_result["states"]:
        state["robot"] = start
        completar_metricas_estado(
            state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=0,
            total_travel_cost=total_travel_cost,
        )
        states.append(state)

    initial_path_state = copiar_estado(initial_result["states"][-1])
    initial_path_state["phase"] = "initial_path"
    initial_path_state["current"] = None
    initial_path_state["current_g"] = "—"
    initial_path_state["current_h"] = "—"
    initial_path_state["current_f"] = "—"
    initial_path_state["active_path"] = list(initial_path)
    initial_path_state["robot"] = start
    initial_path_state["message"] = (
        f"Ruta inicial encontrada: {len(initial_path) - 1} movimientos. "
        "El robot comienza a seguirla."
    )
    completar_metricas_estado(
        initial_path_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=0,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, initial_path_state, 8)

    for step in range(1, travelled_steps + 1):
        movement_state = copiar_estado(initial_path_state)
        movement_state["phase"] = "movement"
        movement_state["robot"] = initial_path[step]
        movement_state["traversed_path"] = initial_path[: step + 1]
        movement_state["message"] = (
            f"El robot avanza por la ruta inicial: paso "
            f"{step} de {travelled_steps}."
        )
        completar_metricas_estado(
            movement_state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=step,
            total_travel_cost=total_travel_cost,
        )
        repetir_estado(states, movement_state, 2)

    obstacle_state = copiar_estado(states[-1])
    obstacle_state["phase"] = "obstacle"
    obstacle_state["dynamic_obstacle"] = dynamic_obstacle
    obstacle_state["previous_path"] = list(initial_path)
    obstacle_state["active_path"] = []
    obstacle_state["message"] = (
        f"Los sensores detectan un obstáculo nuevo en {dynamic_obstacle}. "
        "La ruta inicial deja de ser válida."
    )
    completar_metricas_estado(
        obstacle_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=travelled_steps,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, obstacle_state, 10)

    traversed_before_replanning = initial_path[: travelled_steps + 1]

    for state in replanning_result["states"]:
        state["phase"] = "replanning"
        state["robot"] = robot_position
        state["dynamic_obstacle"] = dynamic_obstacle
        state["previous_path"] = list(initial_path)
        state["traversed_path"] = list(traversed_before_replanning)
        state["message"] = (
            "A* vuelve a ejecutarse desde la posición actual del robot. "
            + state["message"]
        )
        completar_metricas_estado(
            state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=travelled_steps,
            total_travel_cost=total_travel_cost,
        )
        states.append(state)

    replanned_state = copiar_estado(replanning_result["states"][-1])
    replanned_state["phase"] = "replanned_path"
    replanned_state["current"] = None
    replanned_state["current_g"] = "—"
    replanned_state["current_h"] = "—"
    replanned_state["current_f"] = "—"
    replanned_state["robot"] = robot_position
    replanned_state["dynamic_obstacle"] = dynamic_obstacle
    replanned_state["previous_path"] = list(initial_path)
    replanned_state["active_path"] = list(replanned_path)
    replanned_state["traversed_path"] = list(traversed_before_replanning)
    replanned_state["message"] = (
        f"Ruta alternativa encontrada: {len(replanned_path) - 1} "
        "movimientos desde la posición actual."
    )
    completar_metricas_estado(
        replanned_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=travelled_steps,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, replanned_state, 10)

    for step in range(1, len(replanned_path)):
        final_movement_state = copiar_estado(replanned_state)
        final_movement_state["phase"] = "final_movement"
        final_movement_state["robot"] = replanned_path[step]
        final_movement_state["traversed_path"] = (
            list(traversed_before_replanning)
            + replanned_path[1: step + 1]
        )
        final_movement_state["message"] = (
            f"El robot sigue la ruta replanificada: "
            f"{step} de {len(replanned_path) - 1} movimientos."
        )
        completar_metricas_estado(
            final_movement_state,
            graph,
            initial_path,
            replanned_path,
            travelled_cost=travelled_steps + step,
            total_travel_cost=total_travel_cost,
        )
        states.append(final_movement_state)

    finished_state = copiar_estado(states[-1])
    finished_state["phase"] = "finished"
    finished_state["robot"] = goal
    finished_state["message"] = (
        f"Objetivo alcanzado. Coste inicial previsto: "
        f"{len(initial_path) - 1}; coste real tras replanificar: "
        f"{total_travel_cost}."
    )
    completar_metricas_estado(
        finished_state,
        graph,
        initial_path,
        replanned_path,
        travelled_cost=total_travel_cost,
        total_travel_cost=total_travel_cost,
    )
    repetir_estado(states, finished_state, 10)

    return {
        "states": states,
        "initial_path": initial_path,
        "replanned_path": replanned_path,
        "dynamic_obstacle": dynamic_obstacle,
        "robot_position_when_blocked": robot_position,
        "travelled_steps": travelled_steps,
        "total_travel_cost": total_travel_cost,
        "initial_expanded": initial_result["expanded_count"],
        "replanned_expanded": replanning_result["expanded_count"],
    }


def validar_camino(graph, path):
    """Comprueba que un camino esté formado por aristas válidas."""

    if not path:
        raise ValueError("El camino no puede estar vacío.")

    for origin, destination in zip(path[:-1], path[1:]):
        if not graph.has_edge(origin, destination):
            raise ValueError(
                f"El movimiento {origin}→{destination} no es válido."
            )


def validar_demostracion(
    occupancy_grid,
    graph,
    start,
    goal,
    result,
):
    """Valida las propiedades esenciales de la demostración."""

    if occupancy_grid[start[0]][start[1]] != FREE:
        raise ValueError("La casilla inicial debe ser transitable.")

    if occupancy_grid[goal[0]][goal[1]] != FREE:
        raise ValueError("La casilla objetivo debe ser transitable.")

    if not nx.is_connected(graph):
        raise ValueError("El grafo de casillas libres debe ser conexo.")

    initial_path = result["initial_path"]
    replanned_path = result["replanned_path"]
    dynamic_obstacle = result["dynamic_obstacle"]
    robot_position = result["robot_position_when_blocked"]

    validar_camino(graph, initial_path)

    if initial_path[0] != start or initial_path[-1] != goal:
        raise ValueError("La ruta inicial no conecta inicio y objetivo.")

    if dynamic_obstacle not in initial_path:
        raise ValueError(
            "El obstáculo dinámico debe bloquear la ruta inicial."
        )

    if replanned_path[0] != robot_position:
        raise ValueError(
            "La ruta replanificada debe comenzar en la posición actual."
        )

    if replanned_path[-1] != goal:
        raise ValueError(
            "La ruta replanificada debe terminar en el objetivo."
        )

    if dynamic_obstacle in replanned_path:
        raise ValueError(
            "La ruta replanificada no puede atravesar el obstáculo."
        )

    replanning_graph = graph.copy()
    replanning_graph.remove_node(dynamic_obstacle)
    validar_camino(replanning_graph, replanned_path)


def imprimir_resumen(graph, result, start, goal):
    """Imprime los resultados principales de la demostración."""

    initial_cost = len(result["initial_path"]) - 1
    replanned_cost = len(result["replanned_path"]) - 1

    print("\n=== Navegación en grid con A* y replanificación ===")
    print(f"Inicio: {start}")
    print(f"Objetivo: {goal}")
    print(f"Vértices transitables: {graph.number_of_nodes()}")
    print(f"Aristas de movimiento: {graph.number_of_edges()}")
    print(f"Ruta inicial: {initial_cost} movimientos")
    print(f"Casillas expandidas inicialmente: {result['initial_expanded']}")
    print(
        "Posición del robot al detectar el obstáculo: "
        f"{result['robot_position_when_blocked']}"
    )
    print(f"Obstáculo dinámico: {result['dynamic_obstacle']}")
    print(
        "Ruta replanificada desde la posición actual: "
        f"{replanned_cost} movimientos"
    )
    print(f"Casillas expandidas al replanificar: {result['replanned_expanded']}")
    print(f"Coste real total: {result['total_travel_cost']} movimientos")
    print(f"Estados de animación: {len(result['states'])}")
```

La función `crear_grafo_desde_grid()` materializa la relación entre cuadrícula y grafo: cada casilla libre se convierte en un vértice y cada movimiento ortogonal posible se convierte en una arista de peso 1.

A* utiliza:

\[
f(n)=g(n)+h(n)
\]

- `g(n)` es el número de movimientos acumulados desde la casilla inicial;
- `h(n)` es la distancia Manhattan hasta el objetivo;
- `f(n)` es la prioridad utilizada para escoger la siguiente casilla.

La función `seleccionar_obstaculo_dinamico()` busca una casilla futura de la ruta inicial que obligue a desviarse, pero comprueba antes que todavía exista una ruta alternativa hasta el objetivo. De esta forma, la demostración siempre muestra una replanificación válida y reproducible.

### 4.2.46. Resultado visual

![Navegación robótica con A* y replanificación dinámica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/02_navegacion_astar_replanificacion.png)

La imagen muestra el estado final de la navegación. Las casillas negras representan obstáculos y las blancas las posiciones transitables que no fue necesario explorar. Las casillas amarillas y azules permiten observar la frontera y la región examinada por A*. La ruta inicial aparece atenuada en gris, mientras que la ruta replanificada se muestra en verde azulado. El aspa roja señala el obstáculo dinámico y el marcador naranja indica que el robot ha alcanzado el objetivo.

El panel lateral resume la transformación del mapa en un grafo y presenta el número de vértices, aristas, casillas abiertas y cerradas. En la parte inferior se conservan las seis fases de la demostración y la comparación entre el coste inicialmente previsto y el coste real después de replanificar.

### 4.2.47. Vídeo o demostración visual

[02_navegacion_astar_replanificacion.webm](https://github.com/user-attachments/assets/2fc1b928-a2a7-4cd9-8af2-2cc8053fa208)

El vídeo debe mostrar la animación completa desde la construcción del mapa hasta la llegada al objetivo. Primero se observa cómo A* expande las casillas y reconstruye la ruta inicial. Después, el robot avanza, aparece un obstáculo sobre el camino y la ruta anterior deja de ser válida. Finalmente, A* vuelve a ejecutarse desde la posición actual, calcula una alternativa y el robot continúa hasta el destino.

El vídeo permite apreciar con claridad que el mapa de ocupación se trata internamente como un grafo dinámico: cuando una casilla deja de ser transitable, se elimina el vértice correspondiente y se calculan nuevas conexiones y una nueva ruta.

### 4.2.48. Resumen rápido

- Los vértices representan lugares, zonas, posiciones o celdas.
- Las aristas representan desplazamientos válidos.
- Los pesos expresan distancia, tiempo, energía, riesgo u otros costes.
- Los grafos pueden ser dirigidos o no dirigidos.
- Un mapa topológico describe conectividad; un mapa métrico describe geometría.
- Una cuadrícula puede interpretarse como un grafo de celdas conectadas.
- Dijkstra calcula caminos mínimos usando costes acumulados.
- A* añade una heurística para orientar la búsqueda hacia el objetivo.
- Los obstáculos pueden bloquear aristas o aumentar sus costes.
- La replanificación actualiza la ruta cuando cambia el entorno.
- La ruta global todavía debe convertirse en movimientos controlables por el robot.

### 4.2.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las casillas transitables como vértices y los movimientos permitidos como aristas |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta la existencia de rutas, la conectividad del mapa y los caminos alternativos |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar las celdas libres, sus vecinos y los costes de movimiento |
| [3.1. Búsqueda en anchura: BFS](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#31-búsqueda-en-anchura-bfs) | Puede calcular rutas con el menor número de movimientos cuando todas las aristas tienen el mismo coste |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Calcula rutas de coste mínimo cuando las aristas representan distancia, tiempo, energía o riesgo |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Es el algoritmo utilizado en el ejemplo para orientar la búsqueda mediante la distancia Manhattan |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica) | Introduce la navegación como uno de los principales usos de los grafos en un robot |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Continúa desde la ruta discreta hasta configuraciones, transiciones válidas y trayectorias sin colisiones |
| [4.4. Grafos en percepción y representación del entorno](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-en-percepción-y-representación-del-entorno) | Explica cómo los sensores permiten identificar obstáculos y actualizar la representación utilizada para navegar |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam) | Relaciona la navegación con la necesidad de localizar al robot y construir o actualizar el mapa |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam) | Permite distinguir el grafo utilizado para estimar poses del grafo utilizado para buscar una ruta |

---

### 4.2.50. Siguiente lectura recomendada

Después de estudiar cómo convertir un mapa de ocupación en un grafo, calcular una ruta mediante A* y replanificar cuando aparece un obstáculo, las siguientes lecturas recomendadas son:

1. [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento)  
   Para pasar de una ruta formada por celdas a un problema más general de estados, configuraciones y movimientos válidos sin colisión.

2. [4.4. Grafos en percepción y representación del entorno](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-en-percepción-y-representación-del-entorno)  
   Para estudiar cómo el robot obtiene información del entorno y detecta los obstáculos que modifican el mapa de navegación.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam)  
   Para comprender cómo un robot puede localizarse y construir un mapa cuando no dispone de una representación completa del entorno.

4. [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#62-pose-graph-slam)  
   Para estudiar cómo las poses y las mediciones forman un grafo de optimización diferente del grafo discreto utilizado por el planificador.

> **Idea de continuidad:**  
> Este apartado ha calculado una ruta sobre una representación discreta del entorno. El siguiente paso es estudiar cómo convertir esa ruta en una secuencia de movimientos que respete la geometría, las colisiones y las restricciones reales del robot.

---

<a id="4-3-grafos-para-planificacion-de-movimiento"></a>

## 4.3. Grafos para planificación de movimiento

La **planificación de movimiento** estudia cómo encontrar una secuencia de movimientos que lleve a un robot desde una configuración inicial hasta una configuración objetivo sin atravesar obstáculos y respetando sus restricciones geométricas y cinemáticas.

En este contexto, un grafo no representa necesariamente habitaciones o zonas completas. Sus vértices pueden representar **configuraciones válidas del robot**, mientras que sus aristas representan **movimientos locales que pueden ejecutarse sin colisión**.

```mermaid
flowchart LR
    A["4.3. Grafos para planificación de movimiento"]
    B["Espacio de configuraciones"]
    C["Colisiones y movimientos válidos"]
    D["PRM y métodos de muestreo"]
    E["Robots móviles y manipuladores"]
    F["Trayectorias y ejecución"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#436-el-espacio-de-configuraciones"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4311-cuándo-existe-una-arista"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4316-probabilistic-roadmap-prm"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4328-planificación-para-un-robot-móvil"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4336-camino-trayectoria-y-control"
```

### 4.3.1. Idea central

Un robot no puede desplazarse directamente entre dos estados cualesquiera. El movimiento debe ser compatible con:

- la forma y el tamaño del robot;
- la posición de los obstáculos;
- los límites de sus articulaciones;
- las direcciones en las que puede moverse;
- la velocidad y la aceleración permitidas;
- la necesidad de evitar colisiones durante toda la transición.

La idea fundamental consiste en construir un grafo:

\[
G=(V,E)
\]

donde:

- cada vértice \(v\in V\) representa una configuración válida del robot;
- cada arista \((u,v)\in E\) representa un movimiento local válido entre dos configuraciones;
- un camino dentro del grafo representa una posible solución al problema de movimiento.

### 4.3.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. distinguir entre posición, pose y configuración;
2. comprender qué es el espacio de configuraciones;
3. representar configuraciones válidas mediante vértices;
4. decidir cuándo dos configuraciones pueden conectarse mediante una arista;
5. entender el papel de la comprobación de colisiones;
6. interpretar el funcionamiento general de PRM;
7. relacionar la planificación de un robot móvil con la de un manipulador;
8. distinguir entre camino geométrico, trayectoria temporal y control;
9. comprender la conexión con Gazebo, MoveIt, Nav2 y la cinemática robótica.

### 4.3.3. Navegación y planificación de movimiento no son exactamente lo mismo

En el apartado anterior se estudió la navegación sobre un mapa de ocupación. Allí, una casilla libre podía convertirse en un vértice y A* buscaba una ruta entre dos casillas.

La planificación de movimiento es más general. No solo pregunta por qué lugares debe pasar el robot, sino también:

- qué configuración exacta debe adoptar;
- si su volumen cabe entre los obstáculos;
- si puede girar o cambiar de orientación;
- si sus articulaciones pueden realizar la transición;
- si el movimiento intermedio permanece libre de colisiones.

Por tanto:

| Navegación | Planificación de movimiento |
|---|---|
| Se centra en llegar a una zona o posición | Se centra en encontrar configuraciones y movimientos ejecutables |
| Puede usar celdas o lugares como vértices | Usa configuraciones completas como vértices |
| Suele trabajar en el espacio físico | Trabaja frecuentemente en el espacio de configuraciones |
| Produce una ruta global | Produce un camino geométrico que después debe convertirse en trayectoria |

### 4.3.4. Posición, pose y configuración

Estos conceptos están relacionados, pero no son equivalentes.

#### Posición

Describe dónde se encuentra un punto del robot. En dos dimensiones puede escribirse como:

\[
p=(x,y)
\]

#### Pose

Incluye la posición y la orientación. Para un robot móvil planar:

\[
q=(x,y,\theta)
\]

#### Configuración

Es el conjunto mínimo de variables necesarias para describir completamente el estado geométrico del robot.

Para un brazo de dos articulaciones rotacionales:

\[
q=(q_1,q_2)
\]

Una configuración no tiene por qué coincidir con una posición cartesiana. En un manipulador, representa normalmente los valores de sus articulaciones.

### 4.3.5. Formulación del problema

Un problema básico de planificación de movimiento contiene:

- una configuración inicial \(q_{inicio}\);
- una configuración objetivo \(q_{objetivo}\);
- una descripción del robot;
- una descripción de los obstáculos;
- un conjunto de restricciones;
- un criterio para comparar soluciones.

Se busca un camino continuo:

\[
\sigma:[0,1]\rightarrow \mathcal{C}_{libre}
\]

que cumpla:

\[
\sigma(0)=q_{inicio}
\]

\[
\sigma(1)=q_{objetivo}
\]

Además, todas las configuraciones recorridas deben permanecer libres de colisión.

### 4.3.6. El espacio de configuraciones

El **espacio de configuraciones**, representado por \(\mathcal{C}\), contiene todas las configuraciones que el robot puede adoptar.

Ejemplos:

- robot puntual en 2D: \(\mathcal{C}=\mathbb{R}^2\);
- robot móvil con orientación: \(\mathcal{C}=\mathbb{R}^2\times S^1\);
- brazo planar de dos articulaciones: \(\mathcal{C}=S^1\times S^1\), considerando articulaciones rotacionales completas;
- manipulador de \(n\) articulaciones: cada configuración puede escribirse como \(q=(q_1,\ldots,q_n)\).

Cada punto de \(\mathcal{C}\) representa una configuración completa del robot.

### 4.3.7. Configuraciones libres y configuraciones en colisión

El espacio de configuraciones se divide en dos regiones:

\[
\mathcal{C}=\mathcal{C}_{libre}\cup\mathcal{C}_{obs}
\]

- \(\mathcal{C}_{libre}\): configuraciones en las que el robot no colisiona;
- \(\mathcal{C}_{obs}\): configuraciones en las que alguna parte del robot intersecta un obstáculo.

El planificador debe construir un camino contenido completamente en \(\mathcal{C}_{libre}\).

No basta con comprobar que la configuración inicial y la final sean válidas. Todas las configuraciones intermedias del movimiento deben serlo también.

### 4.3.8. Por qué transformar el problema al espacio de configuraciones

En el espacio físico puede resultar difícil razonar simultáneamente sobre:

- la posición del robot;
- su orientación;
- su tamaño;
- la posición de cada articulación;
- las colisiones de todas sus partes.

El espacio de configuraciones transforma el problema en otro más abstracto:

> mover un punto, que representa la configuración completa del robot, desde \(q_{inicio}\) hasta \(q_{objetivo}\) evitando la región \(\mathcal{C}_{obs}\).

Esta transformación no elimina la dificultad, pero permite formular el problema de manera matemática y aplicar algoritmos de búsqueda sobre grafos.

### 4.3.9. Robot puntual y robot con volumen

Un robot puntual puede considerarse libre siempre que su posición no coincida con un obstáculo.

Sin embargo, un robot real tiene anchura, longitud y forma. Aunque su centro no esté dentro de un obstáculo, una parte de su cuerpo podría colisionar.

Una técnica habitual consiste en ampliar los obstáculos según el radio o la geometría del robot. Después, el robot puede tratarse aproximadamente como un punto que se mueve entre los obstáculos ampliados.

Esta operación introduce un **margen de seguridad** y simplifica la comprobación geométrica.

### 4.3.10. Qué representa un vértice

En un grafo de planificación de movimiento, un vértice puede representar:

- una posición \((x,y)\) de un robot puntual;
- una pose \((x,y,\theta)\) de un robot móvil;
- una configuración articular \((q_1,q_2)\);
- una configuración de un manipulador de más grados de libertad;
- una muestra aleatoria de \(\mathcal{C}_{libre}\);
- una configuración inicial u objetivo añadida expresamente al grafo.

El significado debe indicarse siempre de forma explícita. Dos grafos pueden tener la misma estructura y representar robots completamente diferentes.

### 4.3.11. Cuándo existe una arista

Dos vértices se conectan cuando existe un movimiento local válido entre sus configuraciones.

Para añadir la arista \((q_i,q_j)\), normalmente se comprueba que:

1. ambas configuraciones pertenecen a \(\mathcal{C}_{libre}\);
2. el robot puede interpolar o desplazarse entre ellas;
3. el movimiento no atraviesa obstáculos;
4. se respetan los límites articulares;
5. se cumplen las restricciones cinemáticas consideradas por el modelo.

Una arista no significa simplemente que dos configuraciones estén cerca. Significa que el planificador local ha aceptado la transición.

### 4.3.12. El planificador local

El **planificador local** intenta conectar dos configuraciones cercanas mediante un movimiento sencillo.

Algunos ejemplos son:

- segmento recto entre dos posiciones 2D;
- interpolación lineal de las articulaciones;
- arco compatible con el giro de un vehículo;
- integración breve de un modelo cinemático;
- movimiento cartesiano restringido del efector final.

El planificador local responde a una pregunta concreta:

> ¿puede el robot pasar directamente de \(q_i\) a \(q_j\) sin colisionar y respetando las restricciones consideradas?

### 4.3.13. Comprobación de colisiones de una arista

Para validar una arista no basta con comprobar sus extremos. La transición debe muestrearse en varios puntos intermedios.

Si se interpola entre \(q_i\) y \(q_j\), pueden comprobarse configuraciones de la forma:

\[
q(\alpha)=(1-\alpha)q_i+\alpha q_j,
\qquad 0\leq \alpha\leq 1
\]

Para cada valor de \(\alpha\), se verifica si el robot colisiona.

Una resolución demasiado baja puede omitir una colisión estrecha. Una resolución excesivamente alta aumenta el coste computacional.

### 4.3.14. Pesos y costes de las aristas

Las aristas pueden tener un peso que represente:

- distancia recorrida;
- cambio articular;
- tiempo estimado;
- consumo energético;
- proximidad a obstáculos;
- dificultad del movimiento;
- suavidad;
- riesgo;
- combinación ponderada de varios criterios.

Para dos posiciones 2D puede utilizarse la distancia euclídea:

\[
w(q_i,q_j)=\sqrt{(x_j-x_i)^2+(y_j-y_i)^2}
\]

Para configuraciones articulares puede emplearse una norma:

\[
w(q_i,q_j)=\lVert q_j-q_i\rVert
\]

El camino final puede calcularse con Dijkstra o A* sobre el roadmap construido.

### 4.3.15. Discretización y muestreo

Existen dos estrategias generales para obtener vértices:

#### Discretización regular

Se divide el espacio en celdas o valores uniformes. Es sencilla, pero el número de estados puede crecer rápidamente al aumentar las dimensiones.

#### Muestreo

Se selecciona un conjunto de configuraciones representativas de \(\mathcal{C}_{libre}\). Después se intenta conectarlas.

El muestreo es especialmente importante cuando el espacio de configuraciones tiene muchas dimensiones y una cuadrícula completa sería demasiado grande.

### 4.3.16. Probabilistic Roadmap: PRM

**PRM**, o *Probabilistic Roadmap*, es un método de planificación basado en muestreo.

Su objetivo es construir un grafo llamado **roadmap**:

- los vértices son configuraciones libres muestreadas;
- las aristas son conexiones locales válidas;
- una búsqueda posterior encuentra un camino dentro del roadmap.

PRM resulta especialmente útil cuando se desea reutilizar el mismo entorno para resolver varias consultas con diferentes configuraciones iniciales y finales.

### 4.3.17. Fases principales de PRM

PRM puede separarse en dos fases.

#### Fase de construcción

1. se generan configuraciones candidatas;
2. se descartan las que están en colisión;
3. se buscan vecinos cercanos;
4. se intentan conexiones mediante un planificador local;
5. se añaden las aristas válidas al roadmap.

#### Fase de consulta

1. se incorporan \(q_{inicio}\) y \(q_{objetivo}\);
2. se conectan con configuraciones cercanas;
3. se ejecuta un algoritmo de caminos mínimos;
4. se reconstruye el camino;
5. opcionalmente se suaviza la solución.

### 4.3.18. Muestreo de configuraciones

El muestreo puede realizarse de distintas maneras:

- aleatorio uniforme;
- mediante una rejilla;
- con secuencias de baja discrepancia;
- aumentando la densidad cerca de obstáculos;
- favoreciendo pasos estrechos;
- combinando muestras aleatorias y deterministas.

En un ejemplo didáctico conviene utilizar una semilla fija para que el roadmap sea reproducible.

### 4.3.19. Descartar muestras en colisión

Cada configuración candidata debe comprobarse antes de entrar en el grafo.

Para un robot puntual en 2D, la comprobación puede consistir en verificar si el punto cae dentro de un obstáculo.

Para un robot con volumen o un manipulador, deben comprobarse las intersecciones entre:

- el cuerpo del robot y los obstáculos;
- cada eslabón y los obstáculos;
- partes diferentes del propio robot, cuando se considere la autocolisión.

Solo las configuraciones válidas pasan a formar parte del roadmap.

### 4.3.20. Selección de vecinos

Una vez aceptada una muestra, PRM intenta conectarla con otras configuraciones cercanas.

Dos criterios frecuentes son:

- conectar con los \(k\) vecinos más próximos;
- conectar con todos los vecinos situados dentro de un radio \(r\).

Un valor demasiado pequeño puede producir un grafo desconectado. Un valor demasiado grande genera muchas comprobaciones de colisión y aristas innecesarias.

### 4.3.21. Validación de las conexiones

Para cada pareja candidata se aplica el planificador local.

Si el segmento o la interpolación atraviesa un obstáculo:

```text
muestra A ───── obstáculo ───── muestra B
```

no se añade la arista.

Si toda la transición es válida:

```text
muestra A ───────────────────── muestra B
```

la arista se incorpora con su peso correspondiente.

Esta etapa transforma una nube de puntos libres en un grafo utilizable.

### 4.3.22. Búsqueda del camino sobre el roadmap

Una vez construido el roadmap, el problema vuelve a ser una búsqueda sobre grafos.

Puede utilizarse:

- BFS, si todas las aristas tienen el mismo coste;
- Dijkstra, si los costes son no negativos;
- A*, si existe una heurística adecuada;
- otros métodos según las restricciones del problema.

La salida es una secuencia:

\[
q_{inicio},q_1,q_2,\ldots,q_k,q_{objetivo}
\]

Cada pareja consecutiva está conectada por una arista validada.

### 4.3.23. Completitud probabilística

PRM no garantiza encontrar una solución con un número finito concreto de muestras, aunque exista un camino.

Sin embargo, bajo condiciones adecuadas, al aumentar el número de muestras aumenta la probabilidad de capturar la conectividad de \(\mathcal{C}_{libre}\). Esta propiedad se denomina **completitud probabilística**.

En términos prácticos:

- pocas muestras pueden no descubrir un paso válido;
- más muestras suelen mejorar la conectividad;
- el coste de construcción también aumenta.

### 4.3.24. Pasos estrechos

Los pasos estrechos constituyen una dificultad importante para los métodos de muestreo.

Si una región libre ocupa muy poco volumen dentro de \(\mathcal{C}\), es poco probable que un muestreo uniforme coloque suficientes vértices en ella.

Posibles estrategias:

- aumentar el número de muestras;
- muestrear cerca de los límites de los obstáculos;
- introducir puntos deterministas en zonas críticas;
- adaptar el radio de conexión;
- utilizar técnicas específicas para pasos estrechos.

### 4.3.25. Número de muestras y densidad del roadmap

Existe un compromiso entre calidad y coste computacional.

| Roadmap poco denso | Roadmap muy denso |
|---|---|
| Menos vértices y aristas | Más vértices y aristas |
| Construcción rápida | Más comprobaciones de colisión |
| Puede quedar desconectado | Mayor probabilidad de encontrar rutas |
| Caminos posiblemente pobres | Caminos generalmente más flexibles |

No existe un único número correcto de muestras para todos los problemas.

### 4.3.26. Suavizado del camino

El camino obtenido sobre el roadmap puede contener giros innecesarios porque debe pasar por los vértices muestreados.

Una técnica sencilla de suavizado consiste en:

1. seleccionar dos configuraciones no consecutivas del camino;
2. comprobar si pueden conectarse directamente;
3. sustituir el tramo intermedio si la conexión es válida;
4. repetir el proceso varias veces.

El suavizado reduce la longitud y el número de cambios de dirección, pero cada atajo debe volver a comprobarse contra colisiones.

### 4.3.27. Reutilización del roadmap

Una ventaja característica de PRM es que la fase costosa de construcción puede reutilizarse.

Si el entorno no cambia, el mismo roadmap puede servir para distintas consultas:

```text
consulta 1: qA → qB
consulta 2: qC → qD
consulta 3: qE → qF
```

En cada consulta solo es necesario conectar el nuevo origen y el nuevo objetivo con el grafo y ejecutar la búsqueda.

Esta propiedad resulta útil en entornos conocidos donde el robot realiza muchas tareas.

### 4.3.28. Planificación para un robot móvil

Para un robot puntual en 2D, cada configuración puede ser:

\[
q=(x,y)
\]

Si también importa la orientación:

\[
q=(x,y,\theta)
\]

Dos posiciones cercanas pueden ser fáciles de conectar para un robot omnidireccional, pero no necesariamente para un vehículo que no puede desplazarse lateralmente.

La definición de las aristas debe reflejar el modelo de movimiento real considerado.

### 4.3.29. Restricciones no holónomas

Un robot tipo automóvil no puede moverse instantáneamente en cualquier dirección. Su movimiento está condicionado por la orientación y el radio de giro.

Por ello, una línea recta entre dos poses puede ser geométricamente libre y, aun así, no ser ejecutable.

En estos casos, el planificador local puede utilizar:

- curvas de Dubins;
- curvas de Reeds-Shepp;
- integración de controles;
- primitivas de movimiento predefinidas;
- modelos cinemáticos específicos.

El grafo debe representar transiciones físicamente realizables, no solo proximidad geométrica.

### 4.3.30. Planificación para un manipulador

En un manipulador, cada vértice puede representar un vector articular:

\[
q=(q_1,q_2,\ldots,q_n)
\]

Una arista representa una transición entre dos configuraciones articulares.

El planificador debe comprobar:

- límites articulares;
- colisiones de los eslabones con el entorno;
- autocolisiones;
- continuidad del movimiento;
- restricciones adicionales de la tarea.

Dos configuraciones cercanas en el espacio articular pueden producir movimientos complejos en el espacio cartesiano.

### 4.3.31. Brazo planar de dos articulaciones

Un brazo planar con dos articulaciones rotacionales puede describirse mediante:

\[
q=(q_1,q_2)
\]

Si las longitudes de los eslabones son \(L_1\) y \(L_2\), la posición del extremo es:

\[
x=L_1\cos(q_1)+L_2\cos(q_1+q_2)
\]

\[
y=L_1\sin(q_1)+L_2\sin(q_1+q_2)
\]

Cada punto del espacio \((q_1,q_2)\) representa una postura completa del brazo, no una posición directa del efector final.

### 4.3.32. El mismo objetivo puede tener varias configuraciones

Un manipulador puede alcanzar una misma posición cartesiana mediante configuraciones diferentes.

Por ejemplo, un brazo de dos eslabones puede llegar a un punto con:

- el codo orientado hacia arriba;
- el codo orientado hacia abajo.

Estas soluciones pueden pertenecer a regiones distintas del espacio de configuraciones y tener diferentes posibilidades de colisión.

El planificador debe elegir una configuración objetivo concreta o considerar varias alternativas válidas.

### 4.3.33. Colisiones de un manipulador

Para validar una configuración de un brazo es necesario construir la geometría de sus eslabones mediante cinemática directa.

Después se comprueba si:

- el primer eslabón intersecta un obstáculo;
- el segundo eslabón intersecta un obstáculo;
- el efector final entra en una zona prohibida;
- existe autocolisión, si la geometría del robot lo permite.

Para validar una arista, esta comprobación debe repetirse en configuraciones intermedias.

### 4.3.34. Roadmap en el espacio articular

Un roadmap de un manipulador puede dibujarse en el plano \((q_1,q_2)\):

- cada punto es una configuración articular libre;
- las regiones prohibidas corresponden a colisiones en el espacio físico;
- las aristas representan interpolaciones articulares válidas;
- el camino es una secuencia de valores articulares.

Aunque el grafo se dibuje en el espacio articular, la validez de cada muestra se decide observando la geometría real del brazo.

### 4.3.35. Interpolación articular

Una transición sencilla entre dos configuraciones puede definirse como:

\[
q(\alpha)=(1-\alpha)q_i+\alpha q_j
\]

Esto produce una interpolación lineal de los ángulos o desplazamientos articulares.

Sin embargo, deben considerarse:

- la periodicidad de los ángulos;
- el sentido de giro más corto;
- los límites articulares;
- las colisiones intermedias;
- la velocidad máxima de cada articulación.

### 4.3.36. Camino, trayectoria y control

Estos tres conceptos deben distinguirse.

#### Camino

Secuencia geométrica de configuraciones sin especificar tiempos.

\[
q_0,q_1,\ldots,q_k
\]

#### Trayectoria

Asigna un tiempo a las configuraciones:

\[
q(t)
\]

Incluye velocidades y, en muchos casos, aceleraciones.

#### Control

Genera las órdenes que hacen que el robot siga la trayectoria:

- velocidades de ruedas;
- pares articulares;
- posiciones objetivo;
- señales de actuadores.

Un camino válido todavía no es una orden directamente ejecutable.

### 4.3.37. Parametrización temporal

Después de encontrar y suavizar un camino, se necesita decidir a qué velocidad recorrerlo.

La parametrización temporal debe respetar:

- velocidad máxima;
- aceleración máxima;
- límites articulares;
- continuidad;
- estabilidad;
- capacidad de seguimiento del controlador.

Dos trayectorias pueden recorrer el mismo camino geométrico con tiempos y velocidades diferentes.

### 4.3.38. Obstáculos dinámicos y replanificación

PRM clásico se adapta especialmente bien a entornos estáticos. Si aparece un obstáculo dinámico, algunas aristas del roadmap pueden dejar de ser válidas.

El sistema puede:

1. identificar las aristas afectadas;
2. eliminarlas o marcarlas como bloqueadas;
3. buscar un camino alternativo;
4. añadir nuevas muestras si el grafo queda desconectado;
5. reconstruir parcialmente el roadmap.

La replanificación combina percepción, actualización del grafo y búsqueda de caminos.

### 4.3.39. Distancia de seguridad e incertidumbre

En un sistema real, la posición del robot y de los obstáculos no se conoce con precisión perfecta.

Por ello, suele añadirse una distancia de seguridad:

- ampliando obstáculos;
- penalizando movimientos próximos a ellos;
- rechazando pasos demasiado estrechos;
- incorporando incertidumbre al coste.

El camino matemáticamente más corto no siempre es el más seguro ni el más fácil de ejecutar.

### 4.3.40. Relación con ROS 2, Nav2 y MoveIt

En un sistema robótico completo pueden coexistir varias capas:

- **Nav2** se utiliza principalmente para navegación de robots móviles;
- los planificadores globales buscan rutas sobre mapas o representaciones discretas;
- los planificadores locales generan comandos inmediatos y evitan obstáculos;
- **MoveIt** proporciona herramientas de planificación para manipuladores;
- los algoritmos basados en muestreo construyen caminos en espacios articulares de varias dimensiones;
- ROS 2 coordina mapas, transformaciones, sensores, planificadores, controladores y actuadores.

El grafo estudiado aquí representa la estructura matemática sobre la que se realiza parte de esa planificación.

### 4.3.41. Relación con Gazebo

Gazebo permite comprobar si el camino calculado puede ejecutarse en una simulación física.

Una demostración completa puede seguir esta secuencia:

1. construir el entorno y los obstáculos;
2. generar el roadmap;
3. calcular un camino libre de colisión;
4. convertirlo en una trayectoria;
5. enviar referencias al robot simulado;
6. observar errores de seguimiento, colisiones o limitaciones dinámicas.

La simulación no sustituye las validaciones matemáticas, pero permite estudiar efectos que un grafo geométrico simplificado no representa.

### 4.3.42. Errores comunes

#### Confundir el espacio físico con el espacio de configuraciones

Una configuración de un brazo no es simplemente la posición de su extremo.

#### Conectar muestras solo porque están cerca

La proximidad no garantiza que la transición esté libre de colisiones.

#### Comprobar únicamente los extremos de una arista

El movimiento puede atravesar un obstáculo entre ambos extremos.

#### Ignorar el tamaño del robot

Una ruta válida para un punto puede ser imposible para un robot con volumen.

#### Usar muy pocas muestras

El roadmap puede quedar desconectado aunque exista una solución.

#### Crear demasiadas conexiones

Aumenta mucho el número de comprobaciones de colisión sin aportar necesariamente mejores caminos.

#### Confundir camino con trayectoria

El camino no contiene por sí solo velocidades, aceleraciones ni tiempos.

#### Ignorar las restricciones cinemáticas

Una conexión geométrica puede no ser ejecutable por el robot real.

### 4.3.43. Criterios para construir un buen grafo de movimiento

Un grafo útil debería cumplir:

1. **validez:** todos los vértices pertenecen a \(\mathcal{C}_{libre}\);
2. **aristas verificadas:** cada transición se ha comprobado completa;
3. **cobertura:** las muestras representan las regiones importantes;
4. **conectividad:** el roadmap contiene alternativas suficientes;
5. **costes coherentes:** los pesos representan el objetivo de planificación;
6. **reproducibilidad:** las demostraciones usan semillas o datos estables;
7. **márgenes de seguridad:** el modelo evita rozar obstáculos;
8. **compatibilidad cinemática:** las aristas respetan el movimiento posible;
9. **eficiencia:** no se añaden comprobaciones o conexiones innecesarias;
10. **claridad semántica:** se explica qué representa cada vértice, arista y peso.

### 4.3.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un roadmap de movimiento?
2. ¿Qué diferencia existe entre \(\mathcal{C}_{libre}\) y \(\mathcal{C}_{obs}\)?
3. ¿Por qué no basta con comprobar los extremos de una arista?
4. ¿Qué función cumple el planificador local?
5. ¿Qué dos fases principales tiene PRM?
6. ¿Por qué los pasos estrechos son difíciles para el muestreo uniforme?
7. ¿Qué ventaja tiene reutilizar un roadmap?
8. ¿Qué representa una configuración de un brazo de dos articulaciones?
9. ¿Por qué un camino no es todavía una trayectoria ejecutable?
10. ¿Cómo puede afectar la aparición de un nuevo obstáculo al grafo?

---

#### 4.3.45. Código del apartado

`03_prm_robot_movil.py`: se hará más adelante, cuando se desarrollen las páginas de la wiki dedicadas a **Gazebo**, **ROS 2**, **controladores** y **descripción de robots mediante URDF/Xacro**.

La implementación futura deberá mantener una separación clara entre la parte correspondiente a los **grafos y la planificación de movimiento** y la infraestructura encargada de mover físicamente el robot simulado.

El script principal del apartado será:

```text
Grafos/04_robotica/03_prm_robot_movil.py
```

Este será el único script que se enlazará como **código principal del apartado 4.3**, porque será el responsable de construir y utilizar el grafo PRM.

Su función no será controlar directamente los motores del robot ni resolver los detalles de bajo nivel de la simulación. Su responsabilidad será exclusivamente algorítmica:

1. definir o recibir el entorno de planificación;
2. representar las configuraciones válidas del robot;
3. comprobar qué configuraciones están libres de colisión;
4. muestrear configuraciones dentro del espacio libre;
5. convertir las configuraciones válidas en vértices;
6. conectar configuraciones cercanas mediante aristas;
7. descartar las aristas cuyo movimiento local atraviese un obstáculo;
8. asignar un coste a cada movimiento;
9. añadir la configuración inicial y la configuración objetivo;
10. calcular un camino sobre el roadmap;
11. validar el camino obtenido;
12. publicar el resultado mediante ROS 2 para que otro nodo lo ejecute.

La idea general será:

```text
Entorno y obstáculos
        ↓
Muestreo de configuraciones
        ↓
Comprobación de colisiones
        ↓
Construcción del roadmap PRM
        ↓
Búsqueda del camino
        ↓
Publicación del camino en ROS 2
        ↓
Nodo controlador externo
        ↓
Robot simulado en Gazebo
```

##### Responsabilidad del script principal

El archivo `03_prm_robot_movil.py` deberá contener funciones semejantes a las siguientes:

```python
def crear_entorno():
    ...

def obtener_configuracion_inicial():
    ...

def obtener_configuracion_objetivo():
    ...

def configuracion_libre_de_colision():
    ...

def movimiento_local_libre_de_colision():
    ...

def muestrear_configuraciones():
    ...

def buscar_vecinos_cercanos():
    ...

def construir_roadmap_prm():
    ...

def conectar_inicio_y_objetivo():
    ...

def calcular_camino_astar():
    ...

def reconstruir_camino():
    ...

def calcular_longitud_camino():
    ...

def convertir_camino_a_mensaje_ros2():
    ...

def publicar_camino():
    ...

def validar_resultados():
    ...
```

El grafo deberá construirse de forma explícita:

- **vértice:** una configuración válida del robot;
- **arista:** un movimiento local posible entre dos configuraciones;
- **peso:** distancia o coste del movimiento;
- **camino:** secuencia de configuraciones desde el inicio hasta el objetivo.

Para un robot móvil sencillo, la primera versión podrá utilizar:

```text
q = (x, y)
```

En ese caso, la orientación del robot no formará parte del roadmap. El controlador externo será el encargado de orientar el robot y generar las velocidades necesarias para recorrer cada segmento.

Esta simplificación deberá explicarse de forma explícita:

> El PRM planifica la trayectoria del centro del robot en el plano. La orientación y las velocidades necesarias para seguirla son calculadas posteriormente por el controlador local.

Una versión más avanzada podrá utilizar:

```text
q = (x, y, θ)
```

pero no será necesaria para la primera demostración.

##### Comprobación de colisiones

La comprobación de colisiones no deberá ocultarse dentro del controlador.

Debe permanecer en `03_prm_robot_movil.py`, porque determina qué vértices y qué aristas forman parte del grafo.

El script deberá considerar:

- dimensiones del entorno;
- geometría de los obstáculos;
- radio o huella del robot;
- configuraciones que dejan al robot dentro de un obstáculo;
- segmentos que atraviesan obstáculos;
- separación mínima de seguridad;
- límites del espacio de trabajo.

Para un robot circular, los obstáculos podrán ampliarse artificialmente con el radio del robot. De esta manera, el robot podrá planificarse como si fuera un punto sin perder la consideración de su tamaño físico.

##### Comunicación con ROS 2

Una vez calculado el camino, el script deberá publicarlo mediante ROS 2.

Una opción adecuada para la primera versión será:

```text
Tema: /prm_path
Tipo: nav_msgs/msg/Path
```

El mensaje contendrá la secuencia ordenada de poses que el robot deberá recorrer.

```text
inicio → q1 → q2 → q3 → ... → objetivo
```

El script principal será un publicador o contendrá un nodo publicador sencillo. No deberá implementar el seguimiento del camino.

En una versión posterior también podrá utilizarse una acción ROS 2 para permitir:

- recibir información sobre el progreso;
- cancelar la ejecución;
- detectar que el robot no puede continuar;
- informar de que el objetivo se ha alcanzado;
- solicitar una nueva planificación.

##### Nodos auxiliares tratados como caja negra

La ejecución física del camino dependerá de otros nodos ROS 2 que no formarán parte del código principal de este apartado.

Estos nodos se tratarán como una **caja negra** y se desarrollarán cuando se creen las páginas específicas de Gazebo y controladores.

La arquitectura prevista será:

```text
03_prm_robot_movil.py
        │
        │ publica nav_msgs/Path
        ▼
Nodo seguidor de caminos
        │
        │ genera comandos de velocidad
        ▼
Controlador ROS 2
        │
        │ controla las ruedas
        ▼
Robot simulado en Gazebo
```

El nodo seguidor de caminos deberá:

- recibir el camino;
- consultar la posición actual del robot;
- seleccionar el siguiente punto;
- calcular el error de posición y orientación;
- generar comandos de avance y giro;
- comprobar cuándo se alcanza cada punto;
- detener el robot al llegar al objetivo.

El controlador de bajo nivel deberá:

- recibir comandos de velocidad;
- accionar las ruedas;
- actualizar las articulaciones;
- integrarse con la simulación;
- publicar la odometría y el estado del robot.

Estos nodos no deberán mezclarse con el algoritmo PRM.

##### Robot y simulación

La demostración futura utilizará un robot móvil descrito mediante URDF o Xacro.

Una estructura posible será:

```text
Grafos/
├── 04_robotica/
│   └── 03_prm_robot_movil.py
├── utils/
│   └── graph_anim.py
├── assets/
│   └── 04_robotica/
│       └── 03_prm_robot_movil.png
└── ros2/
    └── prm_robot_movil/
        ├── description/
        │   └── robot.urdf.xacro
        ├── worlds/
        │   └── entorno_prm.sdf
        ├── config/
        │   └── controllers.yaml
        ├── launch/
        │   └── prm_gazebo.launch.py
        └── prm_robot_movil/
            └── path_follower.py
```

En la wiki del apartado 4.3 solo deberá enlazarse el script:

```text
Grafos/04_robotica/03_prm_robot_movil.py
```

Los demás archivos se explicarán en las páginas dedicadas a ROS 2, URDF, Gazebo y controladores.

##### Posible ampliación con un brazo robótico

Más adelante podrá añadirse un segundo ejemplo:

```text
Grafos/04_robotica/04_brazo_2d_configuraciones.py
```

En ese caso, cada vértice representará una configuración articular:

```text
q = (θ1, θ2)
```

La cinemática inversa se tratará como un nodo auxiliar externo:

```text
Pose cartesiana objetivo
        ↓
Nodo de cinemática inversa
        ↓
Configuración articular objetivo
        ↓
PRM en el espacio (θ1, θ2)
        ↓
Trayectoria articular
        ↓
Controlador de articulaciones
        ↓
Brazo simulado en Gazebo
```

El algoritmo PRM no deberá recibir directamente una pose cartesiana si trabaja en el espacio articular. Deberá recibir una configuración inicial y una configuración objetivo.

La cinemática inversa se utilizará únicamente para convertir la pose deseada en una o varias configuraciones articulares candidatas.

---

#### 4.3.46. Resultado visual del apartado

`03_prm_robot_movil.png`: se hará más adelante, cuando se cree el código del apartado y se integre con ROS 2 y Gazebo.

El resultado visual deberá dividir claramente la explicación algorítmica y la ejecución física.

##### Visualización del grafo

La imagen principal de la wiki deberá generarse mediante el script del apartado y mostrar, como mínimo:

- límites del entorno;
- obstáculos;
- tamaño o huella del robot;
- configuraciones muestreadas;
- configuraciones rechazadas por colisión;
- vértices válidos del roadmap;
- aristas válidas;
- configuración inicial;
- configuración objetivo;
- camino final resaltado;
- longitud total del camino;
- número de vértices;
- número de aristas.

Una distribución recomendable será una imagen con dos paneles.

**Panel izquierdo: construcción del roadmap**

Deberá mostrar:

- obstáculos;
- muestras válidas;
- algunas muestras rechazadas;
- conexiones aceptadas;
- conexiones rechazadas por colisión;
- origen y objetivo.

**Panel derecho: resultado de la planificación**

Deberá mostrar:

- roadmap atenuado;
- camino final resaltado;
- configuración inicial;
- configuración objetivo;
- coste o longitud del camino;
- información resumida del grafo.

Una leyenda posible será:

| Elemento | Significado |
|---|---|
| Gris oscuro | Obstáculo |
| Blanco | Espacio libre |
| Azul | Configuración válida |
| Rojo tenue | Configuración rechazada |
| Gris claro | Arista válida del roadmap |
| Naranja | Configuración o arista examinada |
| Verde | Configuración inicial |
| Rojo | Configuración objetivo |
| Morado | Camino final |

La imagen deberá poder entenderse sin reproducir el vídeo.

##### Visualización en RViz

Cuando se realice la integración con ROS 2, también será recomendable mostrar el camino en RViz.

RViz podrá representar:

- mapa u obstáculos;
- configuración inicial;
- configuración objetivo;
- roadmap mediante marcadores;
- camino publicado;
- pose actual del robot;
- trayectoria recorrida.

El roadmap podrá publicarse mediante marcadores, mientras que el camino se publicará mediante un mensaje de tipo `nav_msgs/msg/Path`.

La visualización de RViz será complementaria. La imagen principal de la wiki seguirá siendo la representación creada por el script del apartado, porque permite explicar mejor la construcción del grafo.

##### Visualización en Gazebo

Gazebo se utilizará para mostrar que el camino calculado puede ejecutarse físicamente.

La escena deberá contener:

- el mismo entorno utilizado por el planificador;
- obstáculos equivalentes a los del script;
- el robot móvil;
- la posición inicial;
- la zona objetivo;
- colisiones activas;
- física y movimiento realista.

Gazebo no deberá ser la única visualización del apartado. Su finalidad será comprobar y mostrar la ejecución del camino, no explicar por sí solo cómo se ha construido el roadmap.

##### Coherencia entre planificador y simulación

El entorno del script y el mundo de Gazebo deberán representar la misma geometría.

Será necesario comprobar:

- misma escala;
- mismos obstáculos;
- mismo origen de coordenadas;
- mismas unidades;
- misma posición inicial;
- misma posición objetivo;
- mismo radio o huella del robot.

Si existe una transformación entre sistemas de referencia, deberá documentarse.

Por ejemplo:

```text
Mapa del planificador: frame `map`
Robot: frame `base_link`
Odometría: frame `odom`
```

El camino publicado deberá expresarse en el sistema de referencia correcto para que el controlador pueda interpretarlo.

---

#### 4.3.47. Vídeo y animación del apartado

`Vídeo de 03_prm_robot_movil.py y de la ejecución en Gazebo`: se hará más adelante, cuando estén desarrolladas las páginas de Gazebo, ROS 2, URDF y controladores.

La demostración completa deberá combinar dos partes:

1. animación de la construcción y utilización del grafo;
2. ejecución física del camino en Gazebo.

La animación del grafo y el vídeo de Gazebo no deben competir entre sí. Cada uno deberá explicar una parte distinta del proceso.

##### Primera parte: animación del roadmap PRM

La animación creada mediante `graph_anim.py` deberá mostrar:

1. aparición del entorno;
2. presentación de los obstáculos;
3. indicación del tamaño del robot;
4. generación progresiva de muestras;
5. rechazo de configuraciones en colisión;
6. incorporación de configuraciones válidas;
7. búsqueda de vecinos cercanos;
8. comprobación de movimientos locales;
9. aceptación de aristas libres;
10. rechazo de aristas que atraviesan obstáculos;
11. incorporación del inicio;
12. incorporación del objetivo;
13. ejecución resumida de A*;
14. reconstrucción del camino;
15. publicación del camino mediante ROS 2.

No será necesario mostrar individualmente todas las muestras y todas las aristas si esto hace que el vídeo sea demasiado largo.

Se podrán agrupar varias operaciones por fotograma, manteniendo algunos ejemplos individuales para explicar:

- una muestra válida;
- una muestra rechazada;
- una arista válida;
- una arista en colisión.

El último estado deberá mostrar un resumen semejante a:

```text
Roadmap construido
Vértices: ...
Aristas: ...
Componentes conectadas: ...
Longitud del camino: ... m
Camino publicado en /prm_path
```

##### Segunda parte: ejecución en Gazebo

Después de mostrar la construcción del grafo, el vídeo deberá continuar con Gazebo.

La secuencia recomendada será:

1. se inicia el mundo de Gazebo;
2. aparece el robot en la configuración inicial;
3. se muestran los obstáculos;
4. el planificador publica el camino;
5. el nodo seguidor recibe el mensaje;
6. el robot comienza a avanzar;
7. el robot corrige su orientación;
8. recorre los distintos segmentos;
9. atraviesa una zona estrecha;
10. evita los obstáculos;
11. llega a la configuración objetivo;
12. el controlador detiene el robot;
13. se confirma que el objetivo ha sido alcanzado.

Durante esta parte podrá mantenerse RViz visible en una segunda ventana para comparar:

- camino planificado;
- pose actual;
- trayectoria realmente recorrida.

##### Reparto de responsabilidades

El vídeo deberá dejar claro qué componente realiza cada tarea:

| Componente | Responsabilidad |
|---|---|
| `03_prm_robot_movil.py` | Construir el grafo y calcular el camino |
| Publicador ROS 2 | Enviar el camino |
| Nodo seguidor | Convertir el camino en referencias de movimiento |
| Controlador | Generar y aplicar las órdenes a las ruedas |
| Gazebo | Simular la física y mostrar el robot |
| RViz | Mostrar el camino, los marcos y el estado del robot |

El código del apartado se centrará en la primera fila de la tabla. Los demás componentes se tratarán como infraestructura auxiliar.

##### Posible replanificación futura

Como ampliación, se podrá introducir un obstáculo dinámico durante la ejecución.

En ese caso:

1. Gazebo mostrará un nuevo obstáculo;
2. el sistema detectará que la ruta deja de ser válida;
3. el controlador detendrá temporalmente el robot;
4. el planificador actualizará el grafo;
5. se calculará un camino alternativo;
6. se publicará la nueva ruta;
7. el robot continuará hacia el objetivo.

Esta ampliación no será obligatoria en la primera versión, pero permitirá conectar el apartado 4.3 con la replanificación estudiada en el apartado 4.2.

##### Marcador para la wiki

Cuando se grabe la demostración completa, el vídeo se insertará manualmente en este apartado.

```text
INSERTAR VÍDEO DE LA CONSTRUCCIÓN DEL ROADMAP PRM Y DE SU EJECUCIÓN EN GAZEBO AQUÍ
```

Hasta que se creen las páginas de Gazebo y controladores, estos apartados permanecerán como especificación detallada del trabajo futuro.

---

### 4.3.48. Resumen rápido

- Una configuración describe completamente el estado geométrico necesario para planificar el movimiento del robot.
- El espacio de configuraciones se divide en configuraciones libres y configuraciones en colisión.
- Los vértices representan configuraciones válidas.
- Las aristas representan movimientos locales que han superado una comprobación de colisiones.
- PRM construye un roadmap mediante muestreo y después resuelve consultas sobre ese grafo.
- Dijkstra o A* pueden buscar el camino final dentro del roadmap.
- Un robot móvil puede requerir posición y orientación; un manipulador utiliza variables articulares.
- Un camino geométrico debe suavizarse y parametrizarse temporalmente antes de convertirse en una trayectoria ejecutable.
- La planificación real debe considerar geometría, cinemática, seguridad e incertidumbre.

---

### 4.3.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las configuraciones como vértices y los movimientos locales válidos como aristas |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Fundamenta la existencia de caminos, componentes desconectadas y alternativas dentro del roadmap |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar muestras, vecinos, aristas y pesos del roadmap |
| [3.3. Caminos mínimos con Dijkstra](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#33-caminos-mínimos-con-dijkstra) | Puede calcular el camino de menor coste después de construir las conexiones válidas |
| [3.4. Caminos mínimos con A*](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#34-caminos-mínimos-con-a) | Permite orientar la búsqueda dentro del roadmap mediante una heurística |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica) | Introduce las configuraciones del robot y los movimientos válidos como una aplicación de los grafos |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Presenta rutas sobre mapas discretos antes de generalizar el problema al espacio de configuraciones |
| [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-para-planificación-de-tareas) | Permite combinar el movimiento físico con decisiones de más alto nivel y dependencias entre acciones |
| [5.2. Variables, mediciones y predicciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#52-variables-mediciones-y-predicciones) | Ayuda a distinguir las configuraciones utilizadas para planificar de las variables estimadas en un grafo de optimización |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam) | Relaciona la planificación con la necesidad de disponer de una estimación de la pose y del mapa |

---

### 4.3.50. Siguiente lectura recomendada

Después de estudiar cómo representar configuraciones, comprobar movimientos locales y construir un roadmap, las siguientes lecturas recomendadas son:

1. [4.4. Grafos para planificación de tareas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-para-planificación-de-tareas)  
   Para pasar de los movimientos geométricos a una secuencia de acciones, dependencias y objetivos de más alto nivel.

2. [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos)  
   Para representar objetos, lugares, propiedades y relaciones que pueden influir en la selección de tareas y movimientos.

3. [5.1. Restricciones como aristas](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-restricciones-como-aristas)  
   Para comprender cómo las relaciones entre variables también pueden expresarse mediante grafos de optimización.

4. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam)  
   Para estudiar cómo el robot estima su pose y construye el mapa que posteriormente utiliza para navegar y planificar.

> **Idea de continuidad:**  
> Este apartado busca una secuencia de configuraciones geométricamente válida. El siguiente nivel consiste en decidir qué tarea debe realizar el robot, en qué orden y qué movimientos debe ejecutar para completar cada acción.

---

<a id="4-4-grafos-para-planificacion-de-tareas"></a>

## 4.4. Grafos para planificación de tareas

La **planificación de tareas** estudia cómo decidir qué acciones debe realizar un robot, en qué orden deben ejecutarse y qué condiciones deben cumplirse antes de comenzar cada una.

En este contexto, un grafo dirigido puede representar una misión robótica:

- cada vértice representa una acción, tarea o estado relevante;
- cada arista dirigida representa una dependencia;
- el sentido de la arista indica qué tarea debe completarse antes;
- un orden topológico proporciona una secuencia de ejecución válida;
- las ramas del grafo permiten expresar tareas alternativas, paralelas o condicionadas.

Por ejemplo, para que un robot transporte un objeto no basta con indicar la acción «transportar». Antes debe detectar el objeto, localizarlo, acercarse, comprobar que puede agarrarlo y cerrar la pinza.

```mermaid
flowchart LR
    A["4.4. Grafos para planificación de tareas"]
    B["Acciones y dependencias"]
    C["DAG y orden topológico"]
    D["Precondiciones y efectos"]
    E["Ejecución, fallos y replanificación"]
    F["ROS 2 Actions y automatización"]

    A --> B
    A --> C
    A --> D
    A --> E
    A --> F

    click A "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#44-grafos-para-planificación-de-tareas"
    click B "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#445-grafo-dirigido-de-tareas"
    click C "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4410-el-grafo-de-tareas-como-dag"
    click D "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4415-precondiciones-y-efectos"
    click E "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4428-fallos-recuperación-y-replanificación"
    click F "https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#4436-relación-con-ros-2-actions"
```

### 4.4.1. Idea central

Una misión robótica suele estar formada por acciones relacionadas entre sí.

Por ejemplo:

```text
detectar objeto
        ↓
acercarse
        ↓
agarrar
        ↓
transportar
        ↓
soltar
```

Estas acciones no pueden ejecutarse en cualquier orden:

- el robot no puede agarrar un objeto que todavía no ha detectado;
- no puede transportarlo si el agarre ha fallado;
- no debe soltarlo antes de alcanzar la zona de entrega;
- no puede comenzar una acción si sus condiciones previas no se cumplen.

La planificación de tareas convierte estas relaciones en un grafo explícito.

### 4.4.2. Qué aprenderás en este apartado

Al finalizar este apartado deberías poder:

1. representar acciones robóticas mediante vértices;
2. representar dependencias mediante aristas dirigidas;
3. distinguir entre tarea, estado, precondición y efecto;
4. interpretar un grafo de tareas como un DAG;
5. detectar dependencias circulares;
6. calcular un orden de ejecución válido;
7. reconocer cuándo varias tareas pueden ejecutarse en paralelo;
8. representar condiciones, alternativas y recuperaciones;
9. diferenciar planificación de tareas, planificación de movimiento y control;
10. relacionar el grafo con ROS 2 Actions, planificación simbólica y automatización.

### 4.4.3. Planificación de tareas y planificación de movimiento

La planificación de tareas y la planificación de movimiento trabajan en niveles diferentes.

| Planificación de tareas | Planificación de movimiento |
|---|---|
| Decide **qué** debe hacer el robot | Decide **cómo moverse** para hacerlo |
| Usa acciones como vértices | Usa configuraciones o poses como vértices |
| Representa dependencias lógicas | Representa movimientos geométricos válidos |
| Produce un orden de acciones | Produce un camino o una trayectoria |
| Puede operar con conceptos simbólicos | Trabaja con geometría, colisiones y cinemática |

Una misión completa puede combinar ambas capas:

```text
Tarea: acercarse al objeto
        ↓
Planificador de movimiento
        ↓
Camino libre de colisiones
        ↓
Controlador
        ↓
Movimiento físico del robot
```

El grafo de tareas no necesita almacenar todos los detalles geométricos. Puede tratar la navegación, el agarre o la percepción como acciones de alto nivel.

### 4.4.4. Acción, tarea, estado y objetivo

Estos términos deben distinguirse.

#### Acción

Operación concreta que el robot puede intentar ejecutar:

```text
detectar_objeto
mover_base
cerrar_pinza
```

#### Tarea

Unidad de trabajo que puede contener una o varias acciones:

```text
recoger_objeto
entregar_pedido
inspeccionar_zona
```

#### Estado

Descripción de hechos que son verdaderos en un instante:

```text
objeto_detectado = verdadero
pinza_cerrada = falso
robot_en_zona_entrega = falso
```

#### Objetivo

Condición que se desea alcanzar:

```text
objeto_en_zona_entrega = verdadero
```

En un grafo sencillo, cada vértice puede representar directamente una acción. En modelos más avanzados también pueden aparecer estados, decisiones o submisiones.

### 4.4.5. Grafo dirigido de tareas

Un grafo de tareas puede escribirse como:

\[
G=(V,E)
\]

donde:

- \(V\) es el conjunto de tareas;
- \(E\) es el conjunto de dependencias dirigidas.

Una arista:

\[
u\rightarrow v
\]

significa:

> La tarea \(u\) debe completarse antes de que la tarea \(v\) pueda ejecutarse.

Por ejemplo:

\[
\text{detectar}\rightarrow\text{acercarse}
\]

indica que la aproximación depende de haber detectado previamente el objeto.

### 4.4.6. Qué representa un vértice

Un vértice puede representar:

- una acción atómica;
- una tarea compuesta;
- una comprobación;
- una condición de espera;
- una operación de percepción;
- una operación de navegación;
- una acción de manipulación;
- una tarea de comunicación;
- una recuperación ante un fallo;
- el inicio o el final de una misión.

El significado de los vértices debe definirse con precisión.

Por ejemplo, el vértice «agarrar objeto» podría significar:

- enviar una orden de cierre a la pinza;
- esperar a que termine la acción;
- verificar la fuerza o la posición;
- devolver éxito o fallo.

Si el significado no está bien definido, el grafo puede parecer correcto y aun así no ser ejecutable.

### 4.4.7. Qué representa una arista

Una arista dirigida puede representar distintos tipos de relación:

- precedencia temporal;
- dependencia de datos;
- necesidad de un recurso;
- condición de seguridad;
- activación de una tarea;
- transición tras un resultado;
- propagación de un fallo;
- relación entre una tarea principal y una recuperación.

La interpretación más sencilla será:

```text
A → B
```

> B no puede comenzar hasta que A haya terminado correctamente.

En ejemplos más avanzados, las aristas podrán etiquetarse:

```text
detectar ──éxito──> acercarse
detectar ──fallo──> volver_a_buscar
```

### 4.4.8. Dependencia directa y dependencia indirecta

Una dependencia es directa cuando existe una arista entre dos tareas.

```text
A → B
```

B depende directamente de A.

Una dependencia es indirecta cuando existe un camino dirigido:

```text
A → B → C
```

C depende indirectamente de A.

Aunque no exista la arista \(A\rightarrow C\), C no podrá ejecutarse antes de A porque B actúa como tarea intermedia.

Esta idea permite evitar aristas redundantes y mantener el grafo legible.

### 4.4.9. Relaciones de precedencia

La precedencia define qué acciones deben ocurrir antes que otras.

Si se escribe:

\[
u\prec v
\]

se indica que \(u\) precede a \(v\).

En una misión bien formada, la precedencia debería ser:

- coherente;
- no contradictoria;
- compatible con las precondiciones;
- suficientemente completa;
- libre de ciclos no deseados.

La relación de precedencia no obliga necesariamente a ejecutar una única tarea cada vez. Dos tareas sin dependencias entre ellas podrían ejecutarse en paralelo.

### 4.4.10. El grafo de tareas como DAG

Cuando las dependencias no contienen ciclos, el grafo es un **grafo dirigido acíclico**, o DAG.

Un DAG es adecuado para representar una misión con un inicio, varias dependencias y una finalización.

Ejemplo:

```text
iniciar sensores ──┐
                   ├──> detectar objeto ──> acercarse
cargar mapa ───────┘
```

Las dos primeras tareas pueden realizarse antes de la detección. El grafo no contiene ninguna dependencia que obligue a volver a una tarea anterior.

### 4.4.11. Por qué un ciclo puede ser un problema

Supongamos que aparecen estas dependencias:

```text
detectar → acercarse
acercarse → agarrar
agarrar → detectar
```

Entonces:

- detectar exige haber agarrado;
- agarrar exige haberse acercado;
- acercarse exige haber detectado.

Ninguna tarea puede comenzar.

El ciclo indica una dependencia circular y hace imposible obtener un orden topológico completo.

No todos los comportamientos repetitivos son errores. Un robot puede patrullar en bucle, pero esa repetición debería representarse mediante:

- una condición externa;
- una estructura de control;
- una máquina de estados;
- un nodo de repetición;
- una nueva instancia de la misión.

No conviene introducirla como una dependencia circular accidental dentro de un DAG.

### 4.4.12. Misión básica de recogida y entrega

Una misión didáctica puede utilizar las siguientes acciones:

1. activar sensores;
2. detectar objeto;
3. estimar pose del objeto;
4. planificar acercamiento;
5. acercarse;
6. verificar alcance;
7. abrir pinza;
8. agarrar;
9. verificar agarre;
10. planificar transporte;
11. transportar;
12. posicionarse para entregar;
13. soltar;
14. verificar entrega;
15. finalizar misión.

Una posible secuencia de dependencias es:

```mermaid
flowchart LR
    A["Activar sensores"]
    B["Detectar objeto"]
    C["Estimar pose"]
    D["Planificar acercamiento"]
    E["Acercarse"]
    F["Verificar alcance"]
    G["Abrir pinza"]
    H["Agarrar"]
    I["Verificar agarre"]
    J["Planificar transporte"]
    K["Transportar"]
    L["Posicionarse para entregar"]
    M["Soltar"]
    N["Verificar entrega"]
    O["Finalizar"]

    A --> B
    B --> C
    C --> D
    D --> E
    E --> F
    G --> H
    F --> H
    H --> I
    I --> J
    J --> K
    K --> L
    L --> M
    M --> N
    N --> O
```

La acción «abrir pinza» puede ejecutarse antes de finalizar la aproximación, siempre que el sistema lo permita.

### 4.4.13. Vértices de inicio y final

Resulta útil añadir dos vértices especiales:

```text
INICIO
FIN
```

El vértice `INICIO` conecta con todas las tareas que no tienen predecesores.

El vértice `FIN` recibe aristas desde las tareas terminales.

Esto facilita:

- visualizar la misión completa;
- comprobar que todas las tareas pertenecen al mismo flujo;
- medir la duración total;
- detectar ramas que no llegan al final;
- construir una única vista del plan.

Estos vértices pueden ser conceptuales y no corresponder a acciones físicas.

### 4.4.14. Tareas disponibles

Una tarea está estructuralmente disponible cuando todos sus predecesores han terminado.

Si \(\operatorname{Pred}(v)\) es el conjunto de predecesores de \(v\), entonces:

\[
v\text{ disponible}
\iff
\forall u\in\operatorname{Pred}(v),\;u\text{ completada}
\]

Sin embargo, esto no siempre es suficiente. También deben cumplirse las precondiciones de la acción.

Por ello conviene distinguir:

- **desbloqueada por el grafo:** sus dependencias han terminado;
- **ejecutable en el mundo:** sus precondiciones son verdaderas.

### 4.4.15. Precondiciones y efectos

Una acción puede describirse mediante:

- precondiciones;
- efectos si termina con éxito;
- efectos si falla;
- recursos necesarios;
- duración o coste.

Ejemplo:

```text
Acción: agarrar_objeto

Precondiciones:
- objeto_detectado
- robot_cerca_del_objeto
- pinza_abierta

Efectos de éxito:
- objeto_agarrado
- pinza_cerrada

Efectos de fallo:
- objeto_agarrado = falso
- requiere_reintento = verdadero
```

Las aristas representan dependencias estructurales. Las precondiciones comprueban que el estado real coincide con lo esperado.

### 4.4.16. Estado simbólico de la misión

El estado puede representarse mediante un conjunto de hechos:

\[
S=\{
\text{objeto\_detectado},
\text{robot\_cerca},
\text{pinza\_abierta}
\}
\]

Cuando una acción termina, modifica el estado:

\[
S'=(S\setminus E^-)\cup E^+
\]

donde:

- \(E^-\) contiene hechos eliminados;
- \(E^+\) contiene hechos añadidos.

Por ejemplo, al cerrar correctamente la pinza:

```text
se elimina: pinza_abierta
se añade: objeto_agarrado
```

Esta representación conecta los grafos de tareas con la planificación simbólica.

### 4.4.17. Ordenamiento topológico

Un **orden topológico** es una secuencia de los vértices de un DAG en la que cada tarea aparece después de todos sus predecesores.

Si existe una arista:

\[
u\rightarrow v
\]

entonces \(u\) debe aparecer antes que \(v\).

Ejemplo:

```text
detectar → acercarse → agarrar → transportar → soltar
```

Un orden válido es:

```text
detectar, acercarse, agarrar, transportar, soltar
```

El orden topológico no indica por sí solo cuánto dura cada tarea ni cómo se ejecuta. Solo respeta las dependencias.

### 4.4.18. Algoritmo de Kahn

El algoritmo de Kahn calcula un orden topológico utilizando los grados de entrada.

Procedimiento:

1. calcular el grado de entrada de cada vértice;
2. insertar en una cola las tareas con grado de entrada cero;
3. extraer una tarea disponible;
4. añadirla al orden;
5. eliminar conceptualmente sus aristas salientes;
6. reducir el grado de entrada de sus sucesores;
7. añadir a la cola los sucesores que quedan con grado cero;
8. repetir hasta procesar todas las tareas.

Si al terminar quedan vértices sin procesar, existe al menos un ciclo.

Este algoritmo también permite mostrar de forma natural qué tareas están disponibles en cada instante.

### 4.4.19. Grado de entrada como número de dependencias pendientes

En un grafo de tareas, el grado de entrada puede interpretarse como el número de dependencias que todavía deben satisfacerse.

Ejemplo:

```text
estimar pose ───────┐
                    ├──> agarrar
abrir pinza ────────┘
```

La tarea `agarrar` tiene inicialmente grado de entrada 2.

Después de terminar `estimar pose`:

```text
dependencias pendientes = 1
```

Después de terminar `abrir pinza`:

```text
dependencias pendientes = 0
```

En ese momento queda estructuralmente disponible.

### 4.4.20. Puede existir más de un orden válido

Un DAG no siempre determina una única secuencia.

Supongamos:

```text
activar cámara ────┐
                   ├──> detectar objeto
abrir pinza ───────┘
```

Dos órdenes parciales válidos son:

```text
activar cámara, abrir pinza, detectar objeto
```

y:

```text
abrir pinza, activar cámara, detectar objeto
```

Ambos respetan las dependencias.

Cuando varias tareas tienen grado de entrada cero, el planificador puede decidir según:

- prioridad;
- duración;
- disponibilidad de recursos;
- consumo energético;
- seguridad;
- proximidad física;
- política del sistema.

### 4.4.21. Tareas paralelas

Dos tareas pueden ejecutarse en paralelo cuando:

- ninguna depende de la otra;
- sus precondiciones son compatibles;
- no compiten por un recurso exclusivo;
- la ejecución simultánea es segura.

Ejemplo:

```text
cargar mapa
activar cámara
comprobar batería
```

Estas tareas podrían comenzar simultáneamente.

El grafo expresa el paralelismo potencial, pero el ejecutor debe comprobar si existen suficientes recursos para aprovecharlo.

### 4.4.22. Barreras de sincronización

Una tarea puede necesitar que terminen varias ramas.

```text
localizar robot ──────┐
                      ├──> planificar acercamiento
estimar pose objeto ──┘
```

`planificar acercamiento` actúa como una barrera de sincronización:

- no puede comenzar tras completar solo una rama;
- debe esperar a ambas;
- su grado de entrada refleja el número de dependencias pendientes.

Este patrón es frecuente cuando una acción necesita información procedente de varios sensores o subsistemas.

### 4.4.23. Duraciones y camino crítico

Si cada tarea tiene una duración estimada \(d(v)\), puede calcularse el instante más temprano de finalización:

\[
T(v)=d(v)+
\max_{u\in\operatorname{Pred}(v)}T(u)
\]

Para una tarea sin predecesores:

\[
T(v)=d(v)
\]

La cadena de dependencias que determina la duración mínima total se denomina **camino crítico**.

Las tareas del camino crítico requieren atención especial porque retrasarlas retrasa toda la misión.

### 4.4.24. Pesos y costes de las tareas

Los vértices o las aristas pueden almacenar costes como:

- duración estimada;
- energía;
- distancia;
- riesgo;
- prioridad;
- consumo de recursos;
- probabilidad de fallo;
- coste económico;
- penalización por retraso.

Una función de coste combinada podría ser:

\[
J=
\alpha T+
\beta E+
\gamma R
\]

donde:

- \(T\) es el tiempo;
- \(E\) es el consumo energético;
- \(R\) es el riesgo;
- \(\alpha,\beta,\gamma\) son pesos elegidos según la misión.

El orden más corto no siempre es el más seguro ni el más eficiente.

### 4.4.25. Recursos compartidos

Dos tareas independientes en el grafo pueden competir por el mismo recurso.

Ejemplos:

- una única cámara;
- un brazo compartido;
- una estación de carga;
- una zona estrecha;
- una herramienta;
- un canal de comunicación;
- un operador humano.

Puede añadirse una restricción de exclusión:

```text
solo una tarea puede usar el brazo cada vez
```

Estas restricciones no siempre se representan bien mediante simples aristas de precedencia. Pueden requerir:

- recursos etiquetados;
- semáforos;
- planificadores temporales;
- nodos de reserva y liberación;
- grafos de conflicto.

### 4.4.26. Alternativas y ramas condicionales

Una misión puede contener decisiones.

Ejemplo:

```text
¿objeto detectado?
   ├── sí  → acercarse
   └── no  → cambiar punto de vista
```

Una arista puede etiquetarse con la condición que la activa.

```text
detectar ──éxito──> acercarse
detectar ──fallo──> buscar_desde_otra_posición
```

Esto amplía el DAG básico hacia un grafo de ejecución condicionado.

Para evitar ambigüedades, debe indicarse si:

- se ejecuta una sola rama;
- se ejecutan todas las ramas;
- una rama es de recuperación;
- varias ramas pueden activarse simultáneamente.

### 4.4.27. Dependencias AND y OR

En una dependencia **AND**, deben completarse todos los predecesores:

```text
A ──┐
    ├──> C
B ──┘
```

C requiere A **y** B.

En una dependencia **OR**, basta con una alternativa:

```text
detectar con cámara ──────┐
                          ├──> objeto localizado
detectar con lidar ───────┘
```

El grafo dirigido simple representa naturalmente el caso AND, porque todos los predecesores cuentan en el grado de entrada.

El caso OR necesita información adicional:

- tipos de arista;
- grupos de alternativas;
- nodos de decisión;
- condiciones de activación.

### 4.4.28. Fallos, recuperación y replanificación

Una acción robótica puede fallar por:

- pérdida de percepción;
- trayectoria bloqueada;
- objeto desplazado;
- agarre incorrecto;
- batería insuficiente;
- timeout;
- controlador no disponible;
- obstáculo inesperado.

El plan debe definir qué ocurre después.

Ejemplo:

```text
agarrar
  ├── éxito → transportar
  └── fallo → abrir pinza → reposicionar → reintentar
```

La recuperación puede:

- repetir la acción;
- ejecutar una tarea alternativa;
- volver a una fase anterior;
- solicitar ayuda;
- cancelar la misión;
- reconstruir el grafo con el nuevo estado.

### 4.4.29. Reintentos y límites

Un reintento no debe crear un bucle infinito sin control.

Conviene definir:

```text
número máximo de intentos
tiempo máximo
condición de cancelación
acción segura de salida
```

Por ejemplo:

```text
intentar agarrar como máximo 3 veces
```

Después del tercer fallo:

```text
dejar el brazo en posición segura
informar del error
finalizar la misión como fallida
```

La repetición pertenece al ejecutor o a una estructura de control supervisada, aunque el grafo pueda representar la rama de recuperación.

### 4.4.30. Planificación jerárquica de tareas

Una tarea de alto nivel puede descomponerse en subtareas.

Ejemplo:

```text
ENTREGAR OBJETO
├── localizar objeto
├── recoger objeto
│   ├── acercarse
│   ├── abrir pinza
│   ├── cerrar pinza
│   └── verificar agarre
└── depositar objeto
    ├── navegar a destino
    ├── posicionar brazo
    ├── abrir pinza
    └── verificar entrega
```

La planificación jerárquica evita construir un único grafo enorme.

Cada tarea compuesta puede tener:

- su propio subgrafo;
- condiciones de entrada;
- condiciones de salida;
- estrategias alternativas;
- políticas de recuperación.

### 4.4.31. Tareas atómicas y tareas compuestas

Una tarea atómica es ejecutada directamente por un componente:

```text
cerrar_pinza
```

Una tarea compuesta se descompone:

```text
recoger_objeto
```

La distinción depende del nivel de abstracción.

Para el planificador de tareas, «navegar hasta la mesa» puede ser atómica. Internamente, Nav2 puede ejecutar planificación global, control local y recuperación.

Esto permite tratar subsistemas complejos como cajas negras con una interfaz bien definida.

### 4.4.32. Relación con máquinas de estados

Una máquina de estados representa:

- estados del sistema;
- transiciones provocadas por eventos;
- comportamientos asociados a cada estado.

Un grafo de tareas representa principalmente:

- acciones pendientes;
- dependencias;
- orden de ejecución;
- paralelismo potencial.

Ambos modelos pueden combinarse:

- el grafo determina qué tarea debe ejecutarse;
- una máquina de estados controla el ciclo interno de una tarea;
- los resultados de la máquina activan nuevas ramas del grafo.

### 4.4.33. Relación con árboles de comportamiento

Un árbol de comportamiento organiza nodos mediante estructuras como:

- secuencia;
- selector;
- paralelo;
- condición;
- acción.

Resulta adecuado para ejecución reactiva.

El grafo de tareas es especialmente claro para:

- visualizar dependencias;
- analizar precedencias;
- calcular órdenes topológicos;
- estudiar el paralelismo;
- detectar ciclos;
- estimar el camino crítico.

Un plan puede convertirse en una estructura ejecutable mediante un árbol de comportamiento, pero ambos modelos no son idénticos.

### 4.4.34. Relación con redes de Petri

Las redes de Petri son útiles cuando se desea representar:

- concurrencia;
- sincronización;
- recursos;
- eventos;
- bloqueos;
- consumo y producción de condiciones.

En una red de Petri:

- los lugares representan condiciones o recursos;
- las transiciones representan acciones;
- las marcas representan el estado actual.

Un DAG de tareas es más sencillo y adecuado para una primera introducción. Las redes de Petri permiten modelar comportamientos concurrentes más complejos.

### 4.4.35. Relación con planificación simbólica

La planificación simbólica describe acciones mediante:

- precondiciones;
- efectos;
- estado inicial;
- objetivo.

El planificador busca una secuencia que transforme el estado inicial en un estado que satisfaga el objetivo.

El resultado puede convertirse en un grafo de tareas:

```text
estado inicial
      ↓
acciones seleccionadas
      ↓
dependencias y orden
      ↓
ejecución de la misión
```

El grafo permite inspeccionar y ejecutar el plan, mientras que el planificador simbólico decide qué acciones son necesarias.

### 4.4.36. Relación con ROS 2 Actions

Una acción de ROS 2 resulta apropiada para tareas que:

- tardan un tiempo en completarse;
- proporcionan información de progreso;
- pueden cancelarse;
- producen un resultado final.

Ejemplos:

```text
navegar hasta una pose
seguir una trayectoria
mover un brazo
agarrar un objeto
inspeccionar una zona
```

Un vértice del grafo puede activar una acción de ROS 2 y esperar:

```text
objetivo enviado
      ↓
feedback
      ↓
resultado: éxito, fallo o cancelación
```

El resultado determina qué vértices quedan disponibles después.

### 4.4.37. Objetivo, feedback y resultado

Una tarea ejecutada mediante una acción puede tener tres flujos principales.

#### Objetivo

Describe qué debe realizarse:

```text
navegar a la zona de carga
```

#### Feedback

Informa del progreso:

```text
distancia restante
porcentaje completado
fase actual
```

#### Resultado

Indica cómo terminó:

```text
éxito
fallo
cancelado
timeout
```

El grafo no necesita implementar el controlador interno. Puede tratar la acción como una caja negra y utilizar su resultado para avanzar por la misión.

### 4.4.38. Ejecutor del grafo de tareas

El ejecutor es el componente que transforma el grafo estático en una misión activa.

Debe mantener, como mínimo, los conjuntos:

```text
pendientes
disponibles
en ejecución
completadas
fallidas
canceladas
```

En cada ciclo:

1. actualiza el resultado de las tareas activas;
2. marca las tareas terminadas;
3. comprueba las dependencias;
4. evalúa precondiciones;
5. selecciona nuevas tareas;
6. reserva recursos;
7. inicia su ejecución;
8. activa recuperaciones cuando sea necesario.

El grafo describe las relaciones. El ejecutor administra el estado dinámico.

### 4.4.39. Robots manipuladores

En una misión de manipulación pueden aparecer tareas como:

```text
detectar objeto
estimar pose
seleccionar agarre
planificar movimiento
abrir pinza
aproximar
cerrar pinza
verificar agarre
transportar
colocar
retirar brazo
```

Cada acción puede delegarse en subsistemas diferentes:

- percepción;
- cinemática inversa;
- planificación de movimiento;
- controlador articular;
- sensor de fuerza;
- pinza.

El grafo coordina estos subsistemas sin sustituirlos.

### 4.4.40. Planificación de tareas multi-robot

En una misión con varios robots también debe decidirse quién ejecuta cada tarea.

Puede representarse mediante atributos:

```text
inspeccionar_A → robot_1
transportar_caja → robot_2
abrir_puerta → robot_3
```

El problema combina:

- dependencias entre tareas;
- asignación de robots;
- capacidades;
- tiempos;
- distancias;
- recursos compartidos;
- comunicación;
- sincronización.

Una tarea puede requerir dos robots simultáneamente:

```text
levantar carga pesada
```

En ese caso es necesaria una barrera de sincronización antes de comenzar.

### 4.4.41. Validación de un plan

Antes de ejecutar el grafo conviene comprobar:

1. que todos los vértices tienen un identificador único;
2. que todas las aristas conectan tareas existentes;
3. que no hay ciclos no permitidos;
4. que existe al menos una tarea inicial;
5. que las tareas terminales llegan al final;
6. que toda tarea es alcanzable desde el inicio;
7. que las precondiciones pueden llegar a satisfacerse;
8. que los recursos solicitados existen;
9. que las ramas de fallo tienen una salida segura;
10. que el plan puede completarse bajo las hipótesis consideradas.

Una validación estructural correcta no garantiza que el mundo real evolucione como se esperaba, pero evita muchos errores antes de comenzar.

### 4.4.42. Errores comunes

#### Dibujar flechas sin definir su significado

Debe quedar claro si indican precedencia, éxito, fallo o transferencia de datos.

#### Confundir una acción con un estado

«Objeto agarrado» es un estado. «Agarrar objeto» es una acción.

#### Construir un ciclo accidental

Una dependencia circular puede impedir que la misión comience.

#### Suponer que existe un único orden

Un DAG puede permitir varias secuencias y tareas paralelas.

#### Ignorar precondiciones

Una tarea desbloqueada por el grafo puede no ser ejecutable en el estado actual.

#### No comprobar los resultados

Enviar una orden no significa que la acción haya terminado con éxito.

#### Mezclar planificación y control

El grafo debe coordinar acciones, no implementar todos los controladores.

#### No diseñar recuperaciones

Las acciones físicas pueden fallar y el plan debe contemplarlo.

#### Permitir reintentos infinitos

Toda repetición debe tener límites y una salida segura.

#### Ignorar recursos compartidos

Dos tareas paralelas pueden competir por el mismo sensor, herramienta o zona.

### 4.4.43. Criterios para construir un buen grafo de tareas

Un grafo de tareas útil debería cumplir:

1. **dirección clara:** cada flecha tiene un significado definido;
2. **ausencia de ciclos accidentales:** el plan principal puede ordenarse;
3. **acciones bien delimitadas:** cada vértice tiene entrada, ejecución y resultado;
4. **precondiciones explícitas:** se conoce cuándo una tarea es ejecutable;
5. **efectos definidos:** se conoce cómo cambia el estado;
6. **fallos contemplados:** existen recuperaciones o salidas seguras;
7. **paralelismo controlado:** las tareas simultáneas no compiten de forma insegura;
8. **recursos identificados:** cada tarea declara lo que necesita;
9. **niveles de abstracción coherentes:** no se mezclan detalles incompatibles;
10. **observabilidad:** el ejecutor puede conocer el estado de cada tarea;
11. **cancelación segura:** una misión puede detenerse de manera controlada;
12. **trazabilidad:** puede explicarse por qué se ejecutó cada acción.

### 4.4.44. Preguntas de comprobación

1. ¿Qué representa un vértice en un grafo de tareas?
2. ¿Qué significa una arista dirigida \(A\rightarrow B\)?
3. ¿Por qué suele utilizarse un DAG?
4. ¿Qué indica el grado de entrada de una tarea?
5. ¿Cuándo queda disponible una tarea?
6. ¿Qué diferencia existe entre dependencia y precondición?
7. ¿Puede haber más de un orden topológico válido?
8. ¿Cuándo pueden ejecutarse dos tareas en paralelo?
9. ¿Qué ocurre si el grafo contiene un ciclo?
10. ¿Qué diferencia existe entre una tarea atómica y una compuesta?
11. ¿Cómo se representa una rama de recuperación?
12. ¿Qué aporta una acción de ROS 2 al ejecutar un vértice?
13. ¿Por qué el grafo no debe implementar directamente el controlador?
14. ¿Qué información adicional necesita una dependencia OR?
15. ¿Qué comprobaciones deben realizarse antes de ejecutar una misión?

---

### 4.4.45. Código del apartado

El código principal de este apartado se encuentra en:

[Ver `04_planificacion_tareas_robot.py` en el repositorio](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/blob/main/Grafos/04_robotica/04_planificacion_tareas_robot.py)

Este script representa una misión robótica mediante un **grafo dirigido acíclico**:

- cada vértice es una tarea;
- cada arista dirigida es una dependencia;
- las tareas almacenan duración, categoría, recurso y resultado programado;
- las aristas pueden activarse siempre, tras un éxito o tras un fallo;
- el ejecutor permite tareas paralelas siempre que no compartan el mismo recurso;
- el primer control de agarre falla de forma programada y activa una rama de recuperación;
- al terminar se calcula el camino crítico del subgrafo realmente ejecutado.

La misión contiene acciones de percepción, planificación, navegación, manipulación, verificación y recuperación. Entre las acciones principales aparecen:

```text
detectar objeto
→ acercarse al objeto
→ agarrar el objeto
→ transportar el objeto
→ soltar el objeto
```

Además, se incluyen tareas auxiliares como la activación de sensores, la carga del mapa, la estimación de la pose, las comprobaciones de agarre y la recuperación tras un fallo.

#### Creación del grafo de tareas

La función `crear_grafo_mision()` construye el `DiGraph`, añade los atributos de cada tarea y crea las dependencias dirigidas con su condición de activación.

```python
def crear_grafo_mision():
    """Crea el DAG de una misión robótica de recogida y entrega."""

    graph = nx.DiGraph()

    for node, attributes in TASKS.items():
        node_attributes = dict(attributes)
        node_attributes.setdefault("programmed_result", SUCCESS)
        graph.add_node(node, **node_attributes)

    for origin, destination, condition in DEPENDENCIES:
        graph.add_edge(
            origin,
            destination,
            condition=condition,
            label=(
                ""
                if condition == ALWAYS
                else "éxito" if condition == SUCCESS else "fallo"
            ),
        )

    graph.graph["resource_order"] = list(RESOURCE_ORDER)
    graph.graph["resource_labels"] = dict(RESOURCE_LABELS)
    graph.graph["start_node"] = "INI"
    graph.graph["end_node"] = "FIN"

    return graph
```

Los vértices se definen en el diccionario `TASKS`. Cada tarea almacena información como:

```python
{
    "name": "Detectar objeto",
    "short_name": "Detectar",
    "category": "percepcion",
    "duration": 3,
    "resource": "camara",
}
```

Las dependencias se definen como ternas:

```text
(origen, destino, condición)
```

Por ejemplo:

```python
("SEN", "DET", ALWAYS)
("VAG1", "PLT", SUCCESS)
("VAG1", "REC1", FAILURE)
```

La primera dependencia indica que la detección requiere que los sensores estén activados. Las otras dos expresan una bifurcación condicionada: si la primera verificación del agarre termina con éxito se continúa hacia el transporte; si falla, se activa la recuperación.

#### Validación estructural del plan

Antes de simular la misión se comprueba que el grafo sea dirigido, acíclico, alcanzable desde `INI` y capaz de conducir a `FIN`.

```python
def validar_grafo_tareas(graph):
    """Valida la estructura estática del grafo antes de ejecutarlo."""

    if not graph.is_directed():
        raise ValueError("La misión debe representarse con un grafo dirigido.")

    if not nx.is_directed_acyclic_graph(graph):
        cycle = nx.find_cycle(graph, orientation="original")
        raise ValueError(f"El grafo de tareas contiene un ciclo: {cycle}")

    start_node = graph.graph["start_node"]
    end_node = graph.graph["end_node"]

    if graph.in_degree(start_node) != 0:
        raise ValueError("La tarea INI no puede tener predecesores.")

    if graph.out_degree(end_node) != 0:
        raise ValueError("La tarea FIN no puede tener sucesores.")

    unreachable = [
        node
        for node in graph.nodes()
        if node != start_node and not nx.has_path(graph, start_node, node)
    ]

    if unreachable:
        raise ValueError(
            "Todas las tareas deben ser alcanzables desde INI: "
            + ", ".join(unreachable)
        )

    dead_ends = [
        node
        for node in graph.nodes()
        if node != end_node and not nx.has_path(graph, node, end_node)
    ]

    if dead_ends:
        raise ValueError(
            "Todas las tareas deben poder conducir a FIN: "
            + ", ".join(dead_ends)
        )

    for node, data in graph.nodes(data=True):
        if data.get("duration", -1) < 0:
            raise ValueError(f"La duración de {node} no puede ser negativa.")

        if not data.get("resource"):
            raise ValueError(f"La tarea {node} debe declarar un recurso.")

    valid_conditions = {ALWAYS, SUCCESS, FAILURE}

    for origin, destination, data in graph.edges(data=True):
        condition = data.get("condition", ALWAYS)

        if condition not in valid_conditions:
            raise ValueError(
                f"Condición desconocida en {origin}→{destination}: {condition}"
            )

    return {
        "topological_order": list(nx.topological_sort(graph)),
        "number_of_tasks": graph.number_of_nodes(),
        "number_of_dependencies": graph.number_of_edges(),
    }
```

Esta validación también calcula un orden topológico y devuelve el número de tareas y dependencias.

#### Comprobación de dependencias

La función siguiente distingue entre:

- dependencias obligatorias de tipo AND;
- ramas condicionales activadas por éxito o fallo.

```python
def dependencias_satisfechas(
    graph,
    node,
    statuses,
    triggered_condition_edges,
):
    """Comprueba dependencias AND y activaciones condicionales OR."""

    incoming = list(graph.in_edges(node, data=True))

    if not incoming:
        return True

    always_edges = [
        (origin, destination)
        for origin, destination, data in incoming
        if data.get("condition", ALWAYS) == ALWAYS
    ]

    conditional_edges = [
        (origin, destination)
        for origin, destination, data in incoming
        if data.get("condition", ALWAYS) != ALWAYS
    ]

    always_ready = all(
        statuses[origin] == COMPLETED
        for origin, _ in always_edges
    )

    if not always_ready:
        return False

    if not conditional_edges:
        return True

    return any(
        edge in triggered_condition_edges
        for edge in conditional_edges
    )
```

Una tarea con varias dependencias permanentes solo queda preparada cuando todas se han completado. En cambio, si recibe varias aristas condicionales, basta con que se haya activado la rama correspondiente al resultado producido.

#### Obtención de las tareas disponibles

```python
def obtener_tareas_disponibles(
    graph,
    statuses,
    triggered_condition_edges,
):
    """Devuelve las tareas pendientes cuyas dependencias están satisfechas."""

    return [
        node
        for node in graph.nodes()
        if statuses[node] == PENDING
        and dependencias_satisfechas(
            graph=graph,
            node=node,
            statuses=statuses,
            triggered_condition_edges=triggered_condition_edges,
        )
    ]
```

Esta función recorre las tareas pendientes y selecciona aquellas cuyas dependencias ya están satisfechas. El conjunto puede contener varias tareas simultáneamente, lo que permite representar paralelismo.

#### Activación de ramas según el resultado

```python
def activar_dependencias_por_resultado(
    graph,
    node,
    result,
    satisfied_edges,
    triggered_condition_edges,
    inactive_condition_edges,
):
    """Actualiza aristas satisfechas, activadas e inactivas tras una tarea."""

    recent_edges = set()

    for _, successor, data in graph.out_edges(node, data=True):
        edge = (node, successor)
        condition = data.get("condition", ALWAYS)

        if condition == ALWAYS:
            if result == SUCCESS:
                satisfied_edges.add(edge)
                recent_edges.add(edge)
            continue

        if condition == result:
            triggered_condition_edges.add(edge)
            satisfied_edges.add(edge)
            recent_edges.add(edge)
        else:
            inactive_condition_edges.add(edge)

    return recent_edges
```

Cuando una tarea termina:

- las aristas permanentes se satisfacen si la tarea tuvo éxito;
- la rama que coincide con el resultado se activa;
- las ramas incompatibles quedan inactivas.

Esto permite representar el fallo del primer agarre sin introducir un ciclo. La recuperación se desarrolla mediante nuevas tareas:

```text
VAG1
  └─ fallo → REC1 → REC2 → AGR2 → VAG2
```

#### Cálculo del camino crítico activo

El camino crítico no se calcula sobre ramas que nunca llegaron a ejecutarse. Primero se construye el subgrafo activo y después se acumulan las duraciones según el orden topológico.

```python
def calcular_camino_critico_activo(
    graph,
    statuses,
    triggered_condition_edges,
):
    """Calcula el camino crítico del subgrafo realmente ejecutado."""

    executed_nodes = {
        node
        for node, status in statuses.items()
        if status in {COMPLETED, FAILED}
    }

    active_graph = nx.DiGraph()

    for node in executed_nodes:
        active_graph.add_node(node, **graph.nodes[node])

    for origin, destination, data in graph.edges(data=True):
        if origin not in executed_nodes or destination not in executed_nodes:
            continue

        condition = data.get("condition", ALWAYS)

        if condition == ALWAYS or (origin, destination) in triggered_condition_edges:
            active_graph.add_edge(origin, destination)

    order = list(nx.topological_sort(active_graph))
    earliest_finish = {}
    predecessor = {}

    for node in order:
        duration = active_graph.nodes[node].get("duration", 0)
        incoming = list(active_graph.predecessors(node))

        if not incoming:
            earliest_finish[node] = duration
            predecessor[node] = None
            continue

        best_predecessor = max(
            incoming,
            key=lambda candidate: earliest_finish[candidate],
        )

        earliest_finish[node] = (
            earliest_finish[best_predecessor] + duration
        )
        predecessor[node] = best_predecessor

    end_node = graph.graph["end_node"]

    if end_node not in predecessor:
        raise ValueError("FIN no pertenece al subgrafo ejecutado.")

    critical_path = [end_node]
    current = end_node

    while predecessor[current] is not None:
        current = predecessor[current]
        critical_path.append(current)

    critical_path.reverse()

    critical_edges = {
        (origin, destination)
        for origin, destination in zip(
            critical_path[:-1],
            critical_path[1:],
        )
    }

    return {
        "path": critical_path,
        "nodes": set(critical_path),
        "edges": critical_edges,
        "duration": earliest_finish[end_node],
        "active_graph": active_graph,
    }
```

La función obtiene:

- el camino crítico;
- sus vértices;
- sus aristas;
- su duración;
- el subgrafo realmente ejecutado.

En esta demostración, el camino crítico incluye la recuperación activada tras el primer agarre fallido.

#### Validación de la ejecución

Al terminar se comprueba que la simulación haya alcanzado `FIN`, que el primer agarre haya fallado, que la recuperación se haya activado, que el segundo agarre haya tenido éxito y que ningún recurso se haya usado simultáneamente por dos tareas.

```python
def validar_ejecucion(graph, result):
    """Comprueba los resultados esenciales de la simulación."""

    statuses = result["statuses"]

    if statuses["FIN"] != COMPLETED:
        raise ValueError("La misión debe alcanzar FIN.")

    if statuses["VAG1"] != FAILED:
        raise ValueError("El primer control de agarre debe fallar.")

    if statuses["VAG2"] != COMPLETED:
        raise ValueError("El segundo control de agarre debe tener éxito.")

    if ("VAG1", "REC1") not in result["triggered_condition_edges"]:
        raise ValueError("El fallo debe activar la rama de recuperación.")

    if ("VAG1", "PLT") not in result["inactive_condition_edges"]:
        raise ValueError("La rama de éxito del primer intento debe desactivarse.")

    if ("VAG2", "PLT") not in result["triggered_condition_edges"]:
        raise ValueError("El segundo agarre debe desbloquear el transporte.")

    if result["total_duration"] <= 0:
        raise ValueError("La duración total debe ser positiva.")

    if result["critical_path"][0] != "INI":
        raise ValueError("El camino crítico debe comenzar en INI.")

    if result["critical_path"][-1] != "FIN":
        raise ValueError("El camino crítico debe terminar en FIN.")

    intervals_by_resource = {}

    for node, start_time in result["start_times"].items():
        duration = graph.nodes[node]["duration"]

        if duration == 0:
            continue

        resource = graph.nodes[node]["resource"]
        interval = (
            start_time,
            result["end_times"][node],
            node,
        )
        intervals_by_resource.setdefault(resource, []).append(interval)

    for resource, intervals in intervals_by_resource.items():
        intervals.sort()

        for first, second in zip(intervals[:-1], intervals[1:]):
            if first[1] > second[0]:
                raise ValueError(
                    f"El recurso {resource} se usa simultáneamente por "
                    f"{first[2]} y {second[2]}."
                )
```

Los resultados deterministas de la demostración son:

| Resultado | Valor |
|---|---:|
| Tareas | 21 |
| Dependencias | 23 |
| Duración total | 34 unidades |
| Tareas inicialmente paralelas | `SEN`, `MAP`, `AP0` |
| Fallo programado | `VAG1` |
| Rama de recuperación | `REC1 → REC2 → AGR2 → VAG2` |
| Estados de la animación | 93 |

---

### 4.4.46. Resultado visual

![Planificación de tareas de una misión robótica](https://raw.githubusercontent.com/IvanCS-Chenfu/M-todos-Matem-ticos/main/Grafos/assets/04_robotica/04_planificacion_tareas_robot.png)

La imagen representa el estado final de la misión.

En la parte superior aparece el grafo dirigido completo. Los vértices corresponden a tareas y las flechas muestran sus dependencias. El camino crítico activo se resalta y atraviesa la rama de recuperación, ya que la primera verificación del agarre termina con fallo.

La rama directa entre `VAG1` y `PLT` queda atenuada porque no llegó a activarse. En su lugar, la ejecución continúa por:

```text
VAG1 → REC1 → REC2 → AGR2 → VAG2 → PLT
```

El panel izquierdo resume el estado final:

- tiempo total igual a 34;
- ninguna tarea disponible;
- ninguna tarea en ejecución;
- 20 tareas completadas;
- una tarea fallida.

La parte inferior muestra una línea temporal por recursos. En ella pueden observarse:

- la ejecución paralela inicial de `SEN`, `MAP` y `AP0`;
- el uso exclusivo de la cámara, el cómputo, la base móvil, el brazo y la verificación;
- la duración de cada tarea;
- el instante final de la misión.

---

### 4.4.47. Vídeo o demostración visual

[04_planificacion_tareas_robot.webm](https://github.com/user-attachments/assets/3c251915-bbc7-49c0-b607-cd748e586c5e)

El vídeo debe mostrar la animación completa desde la validación inicial del DAG hasta el resumen final.

Durante la reproducción se observa:

1. la presentación del grafo completo;
2. la activación de `INI`;
3. el desbloqueo simultáneo de `SEN`, `MAP` y `AP0`;
4. la ejecución paralela de tareas que utilizan recursos diferentes;
5. la aparición progresiva de nuevas tareas disponibles;
6. la reducción de dependencias pendientes;
7. la ejecución de percepción, planificación, navegación y manipulación;
8. el fallo programado de `VAG1`;
9. la desactivación de la rama directa de éxito;
10. la activación de la rama de recuperación;
11. el segundo intento de agarre;
12. la continuación hacia el transporte y la entrega;
13. la llegada a `FIN`;
14. el resaltado del camino crítico activo;
15. el resumen temporal y el uso de recursos.

La animación permite comprender que el grafo no es solamente una lista fija de acciones. Durante la ejecución, las tareas cambian de estado, compiten por recursos, desbloquean sucesoras y activan ramas distintas según su resultado.

---

### 4.4.48. Resumen rápido

- Las acciones de una misión pueden representarse como vértices de un grafo dirigido.
- Las aristas expresan dependencias y precedencias.
- Un DAG permite calcular un orden topológico.
- El grado de entrada indica cuántas dependencias estructurales permanecen pendientes.
- Varias tareas pueden quedar disponibles simultáneamente.
- La ausencia de una dependencia no garantiza que dos tareas puedan ejecutarse en paralelo: también deben comprobarse recursos y seguridad.
- Las precondiciones describen cuándo una acción puede ejecutarse.
- Los efectos describen cómo cambia el estado tras la acción.
- Las ramas condicionadas permiten diferenciar éxito, fallo y recuperación.
- Las tareas compuestas pueden descomponerse en subgrafos.
- ROS 2 Actions permite ejecutar acciones largas con objetivo, feedback, cancelación y resultado.
- El grafo coordina los subsistemas; los controladores y planificadores especializados pueden tratarse como cajas negras.

---

### 4.4.49. Conexiones con otras páginas

| Página / apartado | Relación |
|---|---|
| [1.2. Elementos básicos de un grafo](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#12-elementos-básicos-de-un-grafo) | Permite interpretar las acciones como vértices y las dependencias como aristas dirigidas |
| [1.3. Tipos de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#13-tipos-de-grafos) | Introduce los grafos dirigidos y los DAG utilizados para representar precedencias |
| [1.4. Caminos, ciclos, conectividad y árboles](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#14-caminos-ciclos-conectividad-y-árboles) | Ayuda a interpretar cadenas de dependencias y a detectar ciclos que bloquean la misión |
| [2.1. Cómo representar un grafo en un ordenador](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#21-cómo-representar-un-grafo-en-un-ordenador) | Explica cómo almacenar tareas, sucesores, predecesores, atributos y estados |
| [3.10. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#310-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Proporciona el algoritmo principal para obtener un orden de ejecución válido |
| [4.1. Por qué los grafos son importantes en robótica](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#41-por-qué-los-grafos-son-importantes-en-robótica) | Presenta los grafos de tareas como una de las representaciones fundamentales en robótica |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Una tarea de navegación puede convertirse en un vértice ejecutado por un planificador y un controlador externos |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Las tareas de acercamiento, agarre o colocación pueden delegar en planificadores geométricos |
| [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos) | Aporta objetos, lugares, propiedades y relaciones que pueden utilizarse para seleccionar y parametrizar tareas |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam) | Las tareas de navegación dependen de la pose y del mapa estimados por el sistema |

---

### 4.4.50. Siguiente lectura recomendada

Después de estudiar cómo representar acciones, dependencias, precondiciones y órdenes de ejecución, las siguientes lecturas recomendadas son:

1. [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#45-grafos-de-conocimiento-y-grafos-semánticos)  
   Para representar los objetos, lugares, propiedades y relaciones que permiten al robot decidir qué tareas tienen sentido.

2. [5.1. De grafos normales a grafos de restricciones](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#51-de-grafos-normales-a-grafos-de-restricciones)  
   Para comprender cómo las relaciones entre variables pueden utilizarse no solo para ordenar acciones, sino también para formular problemas de estimación y optimización.

3. [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4)#61-introducción-a-slam)  
   Para estudiar cómo el robot obtiene el mapa y la pose que necesitan muchas tareas de navegación y manipulación.

4. [7.1. Librerías y herramientas de optimización de grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5)#71-librerías-y-herramientas-de-optimización-de-grafos)  
   Para conocer herramientas que permiten implementar, visualizar y analizar estructuras de grafos dentro de sistemas robóticos.

> **Idea de continuidad:**  
> El grafo de tareas indica qué acciones deben ejecutarse y en qué orden. El siguiente apartado añade conocimiento semántico para que el robot pueda razonar sobre qué objetos existen, dónde están y qué relaciones mantienen.

---

<a id="continuacion-en-grafos-3"></a>

## ➡️ Continuación de la hoja

### [Grafos (3) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3))
- **4.5. Grafos de conocimiento y grafos semánticos.**
- **5.1–5.6. Matemáticas para optimización en grafos.**

### [Grafos (4) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(4))
- **5.7. Jacobianos y estructura dispersa.**
- **6.1–6.4. Introducción a SLAM, Pose Graph SLAM, loop closure y landmarks.**

### [Grafos (5) →](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(5))
- **6.5–6.8. Error pose-landmark, asociación de datos, funciones robustas y SLAM multi-robot.**
- **7. Herramientas, ejercicios y proyecto final.**
- **8. Resumen, códigos y conexiones.**

> **Siguiente lectura recomendada:**  
> [4.5. Grafos de conocimiento y grafos semánticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(3)#4-5-grafos-de-conocimiento-y-grafos-semanticos)

---

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)  
[⬅️ Volver a la página 1 de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)