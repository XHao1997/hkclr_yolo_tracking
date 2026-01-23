import numpy as np
S = np.array([[4., 2.],
              [2., 3.]])
L = np.linalg.cholesky(S)
print(L)
# [[2.         0.        ]
#  [1.         1.41421356]]
print(np.dot(L, L.T))