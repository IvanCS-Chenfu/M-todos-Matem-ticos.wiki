<a id="grafos-2"></a>

# Grafos (2)

> Continuación de la hoja **Grafos** de la subwiki **Métodos Matemáticos**. Esta página comienza en el apartado **3.7** y reúne el resto del temario hasta el apartado **8.4**.

## ⬅️ Página anterior

[Volver a la página principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

En la página principal se encuentran:

- **1. Fundamentos de grafos:** conceptos básicos, tipos, caminos, ciclos, conectividad, árboles y bosques.
- **2. Representación computacional:** matrices, listas de adyacencia y estructuras utilizadas para almacenar grafos.
- **3.1–3.6. Algoritmos fundamentales:** BFS, DFS, Dijkstra, A*, otros algoritmos de caminos mínimos, Prim y Kruskal.

> La primera página termina después del apartado **3.6. Árboles de expansión mínima: Prim y Kruskal**.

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
   - [4.5. Grafos de conocimiento y grafos semánticos](#4-5-grafos-de-conocimiento-y-grafos-semanticos)

5. [Matemáticas para optimización en grafos](#5-matematicas-para-optimizacion-en-grafos)
   - [5.1. De grafos normales a grafos de restricciones](#5-1-de-grafos-normales-a-grafos-de-restricciones)
   - [5.2. Variables, mediciones, predicciones y errores](#5-2-variables-mediciones-predicciones-y-errores)
   - [5.3. Funciones de coste y mínimos cuadrados](#5-3-funciones-de-coste-y-minimos-cuadrados)
   - [5.4. Incertidumbre, covarianza y matriz de información](#5-4-incertidumbre-covarianza-y-matriz-de-informacion)
   - [5.5. Priors y anclaje del grafo](#5-5-priors-y-anclaje-del-grafo)
   - [5.6. Optimización no lineal](#5-6-optimizacion-no-lineal)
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
| [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#36-árboles-de-expansión-mínima-prim-y-kruskal) | Kruskal utiliza Union-Find |
| [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico) | Permite contrastar conectividad no dirigida con estructura dirigida |
| [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación) | Las componentes indican regiones alcanzables |
| [4.3. Grafos para planificación de movimiento](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#43-grafos-para-planificación-de-movimiento) | Evita planificar entre estados desconectados |
| [6.1. Introducción a SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#61-introducción-a-slam) | Un mapa puede contener regiones todavía no relacionadas |
| [6.2. Pose Graph SLAM](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#62-pose-graph-slam) | Union-Find puede mantener conectividad entre subgrafos |
| [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#68-slam-multi-robot) | Las correspondencias pueden fusionar componentes de mapas |

---

### 3.7.44. Siguiente lectura recomendada

Después de estudiar Union-Find y componentes conectadas, las siguientes lecturas recomendadas son:

1. [3.8. Grafos dirigidos acíclicos y ordenamiento topológico](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#38-grafos-dirigidos-acíclicos-y-ordenamiento-topológico)  
   Para estudiar dependencias dirigidas sin ciclos.

2. [3.9. Flujo máximo y cortes mínimos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#39-flujo-máximo-y-cortes-mínimos)  
   Para profundizar en cortes y capacidad de conexión.

3. [4.2. Grafos para navegación](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#42-grafos-para-navegación)  
   Para aplicar componentes a regiones alcanzables.

4. [6.8. SLAM multi-robot](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos-(2)#68-slam-multi-robot)  
   Para analizar la fusión de submapas y grafos de distintos robots.

> **Idea de continuidad:**  
> Union-Find organiza conectividad no dirigida mediante conjuntos disjuntos. El siguiente apartado estudiará grafos dirigidos acíclicos, donde la ausencia de ciclos permite ordenar dependencias.

---

<a id="3-8-grafos-dirigidos-aciclicos-y-ordenamiento-topologico"></a>

## 3.8. Grafos dirigidos acíclicos y ordenamiento topológico

> **Estado:** apartado preparado para su desarrollo.

Estudiará los DAG, las dependencias dirigidas, la detección de ciclos y los algoritmos de ordenamiento topológico.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="3-9-flujo-maximo-y-cortes-minimos"></a>

## 3.9. Flujo máximo y cortes mínimos

> **Estado:** apartado preparado para su desarrollo.

Introducirá redes de flujo, capacidades, caminos aumentantes y la relación entre flujo máximo y corte mínimo.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="3-10-centralidad-pagerank-y-comunidades"></a>

## 3.10. Centralidad, PageRank y comunidades

> **Estado:** apartado preparado para su desarrollo.

Reunirá métricas de importancia de vértices, PageRank y métodos para identificar comunidades dentro de una red.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-grafos-aplicados-a-robotica"></a>

# 4. Grafos aplicados a robótica

> **Estado:** apartado preparado para su desarrollo.

Aplicación de las estructuras y algoritmos de grafos a navegación, planificación, conocimiento y sistemas robóticos.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-1-por-que-los-grafos-son-importantes-en-robotica"></a>

## 4.1. Por qué los grafos son importantes en robótica

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo los grafos representan lugares, estados, acciones, restricciones, observaciones y relaciones.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-2-grafos-para-navegacion"></a>

## 4.2. Grafos para navegación

> **Estado:** apartado preparado para su desarrollo.

Relacionará mapas topológicos, regiones alcanzables, costes de desplazamiento y búsqueda de rutas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-3-grafos-para-planificacion-de-movimiento"></a>

## 4.3. Grafos para planificación de movimiento

> **Estado:** apartado preparado para su desarrollo.

Estudiará grafos de configuraciones, espacios de estados y conexiones válidas entre movimientos.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-4-grafos-para-planificacion-de-tareas"></a>

## 4.4. Grafos para planificación de tareas

> **Estado:** apartado preparado para su desarrollo.

Describirá dependencias entre acciones, precedencias, DAG y secuenciación de tareas robóticas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="4-5-grafos-de-conocimiento-y-grafos-semanticos"></a>

## 4.5. Grafos de conocimiento y grafos semánticos

> **Estado:** apartado preparado para su desarrollo.

Introducirá relaciones entre objetos, lugares, conceptos y propiedades para razonamiento semántico.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-matematicas-para-optimizacion-en-grafos"></a>

# 5. Matemáticas para optimización en grafos

> **Estado:** apartado preparado para su desarrollo.

Base matemática para formular y resolver grafos de restricciones y problemas de estimación.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-1-de-grafos-normales-a-grafos-de-restricciones"></a>

## 5.1. De grafos normales a grafos de restricciones

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo nodos y aristas pasan a representar variables y restricciones matemáticas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-2-variables-mediciones-predicciones-y-errores"></a>

## 5.2. Variables, mediciones, predicciones y errores

> **Estado:** apartado preparado para su desarrollo.

Definirá las cantidades estimadas, las observaciones disponibles y los residuos entre predicción y medida.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-3-funciones-de-coste-y-minimos-cuadrados"></a>

## 5.3. Funciones de coste y mínimos cuadrados

> **Estado:** apartado preparado para su desarrollo.

Mostrará cómo combinar errores en una función objetivo y minimizarla mediante mínimos cuadrados.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-4-incertidumbre-covarianza-y-matriz-de-informacion"></a>

## 5.4. Incertidumbre, covarianza y matriz de información

> **Estado:** apartado preparado para su desarrollo.

Relacionará la confianza de las mediciones con matrices de covarianza e información.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-5-priors-y-anclaje-del-grafo"></a>

## 5.5. Priors y anclaje del grafo

> **Estado:** apartado preparado para su desarrollo.

Explicará por qué algunas variables deben fijarse o recibir información previa para eliminar ambigüedades.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-6-optimizacion-no-lineal"></a>

## 5.6. Optimización no lineal

> **Estado:** apartado preparado para su desarrollo.

Introducirá la linealización iterativa y métodos habituales para resolver funciones de coste no lineales.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="5-7-jacobianos-y-estructura-dispersa"></a>

## 5.7. Jacobianos y estructura dispersa

> **Estado:** apartado preparado para su desarrollo.

Estudiará derivadas, bloques jacobianos y la estructura dispersa que permite optimizar grafos grandes.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-graph-slam-y-slam-basado-en-grafos"></a>

# 6. Graph SLAM y SLAM basado en grafos

> **Estado:** apartado preparado para su desarrollo.

Aplicación de grafos de restricciones a la estimación conjunta de trayectoria y mapa.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-1-introduccion-a-slam"></a>

## 6.1. Introducción a SLAM

> **Estado:** apartado preparado para su desarrollo.

Presentará el problema de localizar un robot mientras construye simultáneamente un mapa.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-2-pose-graph-slam"></a>

## 6.2. Pose Graph SLAM

> **Estado:** apartado preparado para su desarrollo.

Modelará las poses como nodos y las mediciones relativas como aristas sujetas a optimización.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-3-loop-closure-o-cierre-de-bucle"></a>

## 6.3. Loop closure o cierre de bucle

> **Estado:** apartado preparado para su desarrollo.

Explicará cómo reconocer lugares revisitados y corregir la deriva acumulada.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-4-landmarks-en-slam"></a>

## 6.4. Landmarks en SLAM

> **Estado:** apartado preparado para su desarrollo.

Añadirá puntos de referencia del entorno y sus observaciones al grafo de estimación.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-5-error-de-observacion-pose-landmark"></a>

## 6.5. Error de observación pose-landmark

> **Estado:** apartado preparado para su desarrollo.

Formulará el residuo entre una observación real y la predicción obtenida desde una pose y un landmark.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-6-asociacion-de-datos"></a>

## 6.6. Asociación de datos

> **Estado:** apartado preparado para su desarrollo.

Estudiará cómo decidir qué observaciones corresponden al mismo elemento del entorno.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-7-funciones-robustas"></a>

## 6.7. Funciones robustas

> **Estado:** apartado preparado para su desarrollo.

Introducirá mecanismos para reducir el efecto de medidas erróneas y asociaciones incorrectas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="6-8-slam-multi-robot"></a>

## 6.8. SLAM multi-robot

> **Estado:** apartado preparado para su desarrollo.

Tratará la relación y fusión de trayectorias, mapas y restricciones procedentes de varios robots.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="7-herramientas-ejercicios-y-proyecto-final"></a>

# 7. Herramientas, ejercicios y proyecto final

> **Estado:** apartado preparado para su desarrollo.

Recursos prácticos para implementar, visualizar y experimentar con algoritmos y optimización de grafos.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="7-1-librerias-y-herramientas-de-optimizacion-de-grafos"></a>

## 7.1. Librerías y herramientas de optimización de grafos

> **Estado:** apartado preparado para su desarrollo.

Recopilará librerías de Python, ROS2 y herramientas especializadas para grafos y Graph SLAM.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="7-2-ejemplos-visuales-y-ejercicios-basicos"></a>

## 7.2. Ejemplos visuales y ejercicios básicos

> **Estado:** apartado preparado para su desarrollo.

Incluirá ejercicios progresivos, figuras, animaciones y comprobaciones de resultados.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="7-3-proyecto-final-graph-slam-2d-guiado"></a>

## 7.3. Proyecto final: Graph SLAM 2D guiado

> **Estado:** apartado preparado para su desarrollo.

Integrará representación, errores, optimización y visualización en una práctica completa.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="8-resumen-codigos-y-conexiones"></a>

# 8. Resumen, códigos y conexiones

> **Estado:** apartado preparado para su desarrollo.

Cierre de la hoja con ideas principales, recursos desarrollados y relaciones con otras disciplinas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="8-1-ideas-principales"></a>

## 8.1. Ideas principales

> **Estado:** apartado preparado para su desarrollo.

Sintetizará los conceptos matemáticos, algorítmicos y robóticos más importantes de la hoja.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="8-2-tabla-de-codigos-y-demos"></a>

## 8.2. Tabla de códigos y demos

> **Estado:** apartado preparado para su desarrollo.

Reunirá los scripts, imágenes, vídeos y demostraciones asociados a cada apartado.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="8-3-conexiones-con-otras-paginas"></a>

## 8.3. Conexiones con otras páginas

> **Estado:** apartado preparado para su desarrollo.

Enlazará esta hoja con matrices, optimización, ROS2, Gazebo, OpenCV, SLAM y otras páginas relacionadas.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

<a id="8-4-posibles-relaciones-con-otras-disciplinas"></a>

## 8.4. Posibles relaciones con otras disciplinas

> **Estado:** apartado preparado para su desarrollo.

Señalará conexiones con informática, control, visión, inteligencia artificial, redes y sistemas distribuidos.

[⬆️ Volver al índice de Grafos (2)](#indice-grafos-2)

---

## ⬅️ Volver a la primera página

[Volver a la página principal de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos)

La página principal contiene:

- **1. Fundamentos de grafos.**
- **2. Representación computacional de grafos.**
- **3.1–3.6. BFS, DFS, Dijkstra, A*, otros caminos mínimos, Prim y Kruskal.**

También puedes regresar directamente a:

- [Índice general de Grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#indice-grafos)
- [3. Algoritmos fundamentales en grafos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-algoritmos-fundamentales-en-grafos)
- [3.6. Árboles de expansión mínima: Prim y Kruskal](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki/Grafos#3-6-arboles-de-expansion-minima-prim-y-kruskal)