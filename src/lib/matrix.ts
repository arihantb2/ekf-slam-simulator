export class Matrix {
  rows: number;
  cols: number;
  data: number[][];

  constructor(rows: number, cols: number, data?: number[][]) {
    this.rows = rows;
    this.cols = cols;
    if (data) {
      this.data = data.map(row => [...row]);
    } else {
      this.data = Array(rows).fill(0).map(() => Array(cols).fill(0));
    }
  }

  static eye(n: number): Matrix {
    const m = new Matrix(n, n);
    for (let i = 0; i < n; i++) m.data[i][i] = 1;
    return m;
  }

  static zeros(rows: number, cols: number): Matrix {
    return new Matrix(rows, cols);
  }

  get(r: number, c: number): number {
    return this.data[r][c];
  }

  set(r: number, c: number, val: number) {
    this.data[r][c] = val;
  }

  add(other: Matrix): Matrix {
    const res = new Matrix(this.rows, this.cols);
    for (let i = 0; i < this.rows; i++) {
      for (let j = 0; j < this.cols; j++) {
        res.data[i][j] = this.data[i][j] + other.data[i][j];
      }
    }
    return res;
  }

  sub(other: Matrix): Matrix {
    const res = new Matrix(this.rows, this.cols);
    for (let i = 0; i < this.rows; i++) {
      for (let j = 0; j < this.cols; j++) {
        res.data[i][j] = this.data[i][j] - other.data[i][j];
      }
    }
    return res;
  }

  mul(other: Matrix | number): Matrix {
    if (typeof other === 'number') {
      const res = new Matrix(this.rows, this.cols);
      for (let i = 0; i < this.rows; i++) {
        for (let j = 0; j < this.cols; j++) {
          res.data[i][j] = this.data[i][j] * other;
        }
      }
      return res;
    }

    if (this.cols !== other.rows) throw new Error('Matrix dimensions do not match for multiplication');
    const res = new Matrix(this.rows, other.cols);
    for (let i = 0; i < this.rows; i++) {
      for (let j = 0; j < other.cols; j++) {
        let sum = 0;
        for (let k = 0; k < this.cols; k++) {
          sum += this.data[i][k] * other.data[k][j];
        }
        res.data[i][j] = sum;
      }
    }
    return res;
  }

  transpose(): Matrix {
    const res = new Matrix(this.cols, this.rows);
    for (let i = 0; i < this.rows; i++) {
      for (let j = 0; j < this.cols; j++) {
        res.data[j][i] = this.data[i][j];
      }
    }
    return res;
  }

  // Only supports 2x2 and 3x3 for now, which is enough if we process measurements sequentially
  // Actually, let's implement a general Gaussian elimination inverse just in case, or stick to 2x2/3x3.
  // For EKF SLAM with range/bearing, S is 2x2.
  inverse2x2(): Matrix {
    if (this.rows !== 2 || this.cols !== 2) throw new Error('Not a 2x2 matrix');
    const a = this.data[0][0];
    const b = this.data[0][1];
    const c = this.data[1][0];
    const d = this.data[1][1];
    const det = a * d - b * c;
    if (Math.abs(det) < 1e-10) throw new Error('Matrix is singular');
    return new Matrix(2, 2, [
      [d / det, -b / det],
      [-c / det, a / det]
    ]);
  }

  inverse3x3(): Matrix {
    if (this.rows !== 3 || this.cols !== 3) throw new Error('Not a 3x3 matrix');
    const m = this.data;
    const det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (Math.abs(det) < 1e-10) throw new Error('Matrix is singular');
    const inv = new Matrix(3, 3);
    inv.data[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det;
    inv.data[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
    inv.data[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
    inv.data[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det;
    inv.data[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
    inv.data[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
    inv.data[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det;
    inv.data[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
    inv.data[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;
    return inv;
  }

  // General inverse using Gauss-Jordan
  inverse(): Matrix {
    if (this.rows !== this.cols) throw new Error('Matrix must be square');
    const n = this.rows;
    if (n === 2) return this.inverse2x2();
    if (n === 3) return this.inverse3x3();

    const aug = new Matrix(n, n * 2);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) aug.data[i][j] = this.data[i][j];
      aug.data[i][i + n] = 1;
    }

    for (let i = 0; i < n; i++) {
      let pivot = aug.data[i][i];
      if (Math.abs(pivot) < 1e-10) {
        let swapRow = -1;
        for (let k = i + 1; k < n; k++) {
          if (Math.abs(aug.data[k][i]) > 1e-10) {
            swapRow = k;
            break;
          }
        }
        if (swapRow === -1) throw new Error('Matrix is singular');
        const temp = aug.data[i];
        aug.data[i] = aug.data[swapRow];
        aug.data[swapRow] = temp;
        pivot = aug.data[i][i];
      }

      for (let j = 0; j < 2 * n; j++) aug.data[i][j] /= pivot;

      for (let k = 0; k < n; k++) {
        if (k !== i) {
          const factor = aug.data[k][i];
          for (let j = 0; j < 2 * n; j++) {
            aug.data[k][j] -= factor * aug.data[i][j];
          }
        }
      }
    }

    const res = new Matrix(n, n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        res.data[i][j] = aug.data[i][j + n];
      }
    }
    return res;
  }

  getBlock(rStart: number, rEnd: number, cStart: number, cEnd: number): Matrix {
    const res = new Matrix(rEnd - rStart, cEnd - cStart);
    for (let i = rStart; i < rEnd; i++) {
      for (let j = cStart; j < cEnd; j++) {
        res.data[i - rStart][j - cStart] = this.data[i][j];
      }
    }
    return res;
  }

  setBlock(rStart: number, cStart: number, m: Matrix) {
    for (let i = 0; i < m.rows; i++) {
      for (let j = 0; j < m.cols; j++) {
        this.data[rStart + i][cStart + j] = m.data[i][j];
      }
    }
  }
}
