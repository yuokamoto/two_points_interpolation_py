"""Batched NumPy evaluation for solved constant-acceleration trajectories."""

from typing import Iterable, List, Optional, Sequence, Tuple, Union
import numpy as np

from .constant_acc import TwoAngleInterpolation, TwoPointInterpolation

TimeInput = Union[float, int, Sequence[float], np.ndarray]
Array1DInput = Union[Sequence[float], np.ndarray]
Array2DInput = Union[Sequence[Sequence[float]], np.ndarray]
AngleFlagInput = Union[bool, Sequence[bool], np.ndarray]


class TrajectoryBatch:
    """Evaluate many solved constant-acceleration trajectories together in NumPy.

    Stacks the piecewise constant-acceleration segments (``t0``, ``dt``, ``a``,
    ``v``, ``p``) and boundary states (``p0``, ``v0``, ``pe``, ``ve``) of solved
    :class:`TwoPointInterpolation` or :class:`TwoAngleInterpolation` instances
    into contiguous ``float64`` arrays, padding shorter rows with zero-duration
    segments.

    Example:
        >>> batch = TrajectoryBatch(trajs)
        >>> p, v, a = batch.get_points(t)
        >>> batch.update(0, new_traj)
    """

    def __init__(
        self,
        trajectories: Iterable[TwoPointInterpolation],
        *,
        normalize_angles: Optional[AngleFlagInput] = None,
    ) -> None:
        """Create a batch evaluator from solved trajectory objects.

        Args:
            trajectories: Solved :class:`TwoPointInterpolation` (or
                :class:`TwoAngleInterpolation`) objects.
            normalize_angles: Controls output angle normalisation to ``[-pi, pi]``.
                When ``None`` (default), rows created from
                :class:`TwoAngleInterpolation` are normalised automatically.
                Pass ``True`` or ``False`` (or a 1D boolean array of length ``N``)
                to override per-row angle normalisation.
        """
        trajs: List[TwoPointInterpolation] = list(trajectories)
        for traj in trajs:
            self._validate_trajectory(traj)

        n = len(trajs)
        max_segs = max((len(tr.dt) for tr in trajs), default=0)
        k = max(3, max_segs)

        self._n: int = n
        self._k: int = k
        self._t0: np.ndarray = np.zeros(n, dtype=np.float64)
        self._p0: np.ndarray = np.zeros(n, dtype=np.float64)
        self._v0: np.ndarray = np.zeros(n, dtype=np.float64)
        self._pe: np.ndarray = np.zeros(n, dtype=np.float64)
        self._ve: np.ndarray = np.zeros(n, dtype=np.float64)
        self._dt: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._a: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._v: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._p: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._seg_start: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._seg_end: np.ndarray = np.zeros((n, k), dtype=np.float64)
        self._duration: np.ndarray = np.zeros(n, dtype=np.float64)

        self._auto_angle: bool = normalize_angles is None
        self._is_angle: np.ndarray = self._build_angle_mask(n, normalize_angles)
        self._any_angle: bool = False
        self._all_angle: bool = False

        for idx, traj in enumerate(trajs):
            self._write_row(idx, traj)
        self._refresh_angle_flags()

    @classmethod
    def from_arrays(
        cls,
        t0: Array1DInput,
        dt: Array2DInput,
        a: Array2DInput,
        v: Array2DInput,
        p: Array2DInput,
        pe: Array1DInput,
        ve: Array1DInput,
        p0: Optional[Array1DInput] = None,
        v0: Optional[Array1DInput] = None,
        *,
        normalize_angles: AngleFlagInput = False,
    ) -> "TrajectoryBatch":
        """Construct a :class:`TrajectoryBatch` directly from segment arrays.

        Args:
            t0: ``(N,)`` trajectory start times.
            dt: ``(N, K)`` non-negative segment durations (shorter rows padded with 0).
            a: ``(N, K)`` segment accelerations.
            v: ``(N, K)`` segment initial velocities.
            p: ``(N, K)`` segment initial positions.
            pe: ``(N,)`` final positions after trajectory completion.
            ve: ``(N,)`` final velocities after trajectory completion.
            p0: Optional ``(N,)`` positions before ``t0``. Defaults to ``p[:, 0]``
                for non-zero duration rows and ``pe`` for zero-duration rows.
            v0: Optional ``(N,)`` velocities before ``t0``. Defaults to ``v[:, 0]``
                for non-zero duration rows and ``ve`` for zero-duration rows.
            normalize_angles: ``bool`` or ``(N,)`` boolean mask enabling output
                angle normalisation to ``[-pi, pi]``.

        Returns:
            A :class:`TrajectoryBatch` evaluating the supplied piecewise segments.
        """
        t0_arr = np.array(t0, dtype=np.float64, copy=True)
        pe_arr = np.array(pe, dtype=np.float64, copy=True)
        ve_arr = np.array(ve, dtype=np.float64, copy=True)

        if t0_arr.ndim != 1:
            raise ValueError(f"t0 must be a 1D array, got shape {t0_arr.shape}")
        n = int(t0_arr.shape[0])
        if pe_arr.shape != (n,) or ve_arr.shape != (n,):
            raise ValueError(
                f"pe and ve must have shape ({n},), got {pe_arr.shape} and {ve_arr.shape}"
            )

        dt_arr = np.array(dt, dtype=np.float64, copy=True)
        a_arr = np.array(a, dtype=np.float64, copy=True)
        v_arr = np.array(v, dtype=np.float64, copy=True)
        p_arr = np.array(p, dtype=np.float64, copy=True)

        if dt_arr.ndim != 2 or dt_arr.shape[0] != n:
            raise ValueError(
                f"dt must be a 2D array with {n} rows, got shape {dt_arr.shape}"
            )
        seg_shape = dt_arr.shape
        if a_arr.shape != seg_shape or v_arr.shape != seg_shape or p_arr.shape != seg_shape:
            raise ValueError(
                f"a, v, and p must match dt shape {seg_shape}, "
                f"got {a_arr.shape}, {v_arr.shape}, {p_arr.shape}"
            )
        if bool(np.any(dt_arr < 0.0)):
            raise ValueError("Segment durations dt must be non-negative")

        k = int(dt_arr.shape[1])
        if k > 0:
            seg_end = np.cumsum(dt_arr, axis=1)
            seg_start = np.zeros_like(seg_end)
            seg_start[:, 1:] = seg_end[:, :-1]
            duration = seg_end[:, -1].copy()
        else:
            seg_end = np.zeros((n, 0), dtype=np.float64)
            seg_start = np.zeros((n, 0), dtype=np.float64)
            duration = np.zeros(n, dtype=np.float64)

        if p0 is not None:
            p0_arr = np.array(p0, dtype=np.float64, copy=True)
            if p0_arr.shape != (n,):
                raise ValueError(f"p0 must have shape ({n},), got {p0_arr.shape}")
        elif k > 0:
            p0_arr = np.where(duration > 0.0, p_arr[:, 0], pe_arr)
        else:
            p0_arr = pe_arr.copy()

        if v0 is not None:
            v0_arr = np.array(v0, dtype=np.float64, copy=True)
            if v0_arr.shape != (n,):
                raise ValueError(f"v0 must have shape ({n},), got {v0_arr.shape}")
        elif k > 0:
            v0_arr = np.where(duration > 0.0, v_arr[:, 0], ve_arr)
        else:
            v0_arr = ve_arr.copy()

        batch = cls.__new__(cls)
        batch._n = n
        batch._k = k
        batch._t0 = t0_arr
        batch._p0 = p0_arr
        batch._v0 = v0_arr
        batch._pe = pe_arr
        batch._ve = ve_arr
        batch._dt = dt_arr
        batch._a = a_arr
        batch._v = v_arr
        batch._p = p_arr
        batch._seg_start = seg_start
        batch._seg_end = seg_end
        batch._duration = duration
        batch._auto_angle = False
        batch._is_angle = cls._build_angle_mask(n, normalize_angles)
        batch._any_angle = False
        batch._all_angle = False
        batch._refresh_angle_flags()
        return batch

    def __len__(self) -> int:
        """Return the number of trajectories in the batch."""
        return self._n

    def get_durations(self) -> np.ndarray:
        """Return a ``(N,)`` array of total durations for each trajectory."""
        result: np.ndarray = self._duration.copy()
        return result

    def get_end_times(self) -> np.ndarray:
        """Return a ``(N,)`` array of end times (``t0 + duration``) for each trajectory."""
        result: np.ndarray = self._t0 + self._duration
        return result

    def update(self, i: int, traj: TwoPointInterpolation) -> None:
        """Replace row ``i`` with a solved trajectory.

        Args:
            i: Row index to update (supports negative indexing).
            traj: Solved :class:`TwoPointInterpolation` or
                :class:`TwoAngleInterpolation` instance.
        """
        if isinstance(i, bool) or not isinstance(i, (int, np.integer)):
            raise TypeError(f"Row index must be an integer, got {type(i).__name__}")
        self._validate_trajectory(traj)

        idx = int(i)
        if idx < 0:
            idx += self._n
        if idx < 0 or idx >= self._n:
            raise IndexError(f"Row index {i} out of range for batch of size {self._n}")

        self._write_row(idx, traj)
        self._refresh_angle_flags()

    def get_points(
        self,
        t: TimeInput,
        normalize_output: bool = True,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Evaluate position, velocity, and acceleration for all rows at time ``t``.

        Matches :meth:`TwoPointInterpolation.get_point` (and
        :meth:`TwoAngleInterpolation.get_point`) row by row:

        - before ``t0``: ``p0``, ``v0``, ``0.0``
        - at or after ``t0 + duration``: ``pe``, ``ve``, ``0.0``
        - otherwise: constant-acceleration integration on the active segment

        Args:
            t: Scalar time or ``(N,)`` array of per-trajectory times.
            normalize_output: If ``True`` (default), normalise output positions to
                ``[-pi, pi]`` for angle trajectories.

        Returns:
            Tuple ``(p, v, a)`` of three ``(N,)`` ``float64`` NumPy arrays.
        """
        t_arr = np.asarray(t, dtype=np.float64)
        if t_arr.ndim == 0 or (t_arr.ndim == 1 and t_arr.shape[0] == self._n):
            tau: np.ndarray = t_arr - self._t0
        else:
            raise ValueError(
                f"t must be a scalar or a 1D array of length {self._n}, "
                f"got shape {t_arr.shape}"
            )

        before = tau < 0.0
        after = tau >= self._duration
        active = ~(before | after)

        p_out: np.ndarray = np.where(before, self._p0, self._pe)
        v_out: np.ndarray = np.where(before, self._v0, self._ve)
        a_out: np.ndarray = np.zeros(self._n, dtype=np.float64)

        if bool(np.any(active)):
            rows = np.flatnonzero(active)
            tau_act = tau[rows]
            seg_idx = np.argmax(tau_act[:, None] <= self._seg_end[rows], axis=1)
            t_in = tau_act - self._seg_start[rows, seg_idx]
            a_in = self._a[rows, seg_idx]
            v_in = self._v[rows, seg_idx]
            p_in = self._p[rows, seg_idx]

            a_out[rows] = a_in
            v_out[rows] = v_in + a_in * t_in
            p_out[rows] = p_in + v_in * t_in + 0.5 * a_in * t_in**2

        if normalize_output and self._any_angle:
            if self._all_angle:
                p_out = np.arctan2(np.sin(p_out), np.cos(p_out))
            else:
                mask = self._is_angle
                p_out[mask] = np.arctan2(np.sin(p_out[mask]), np.cos(p_out[mask]))

        return p_out, v_out, a_out

    @staticmethod
    def _validate_trajectory(traj: TwoPointInterpolation) -> None:
        if not isinstance(traj, TwoPointInterpolation):
            raise TypeError(
                f"Expected TwoPointInterpolation instance, got {type(traj).__name__}"
            )
        if not traj.trajectory_calced:
            raise RuntimeError(
                "Trajectory not calculated yet. Call calc_trajectory() first."
            )

    @staticmethod
    def _build_angle_mask(
        n: int,
        normalize_angles: Optional[AngleFlagInput],
    ) -> np.ndarray:
        if normalize_angles is None:
            return np.zeros(n, dtype=bool)
        if isinstance(normalize_angles, (bool, np.bool_)):
            return np.full(n, bool(normalize_angles), dtype=bool)
        mask = np.array(normalize_angles, dtype=bool, copy=True)
        if mask.ndim != 1 or mask.shape[0] != n:
            raise ValueError(
                f"normalize_angles must be a bool or 1D array of length {n}, "
                f"got shape {mask.shape}"
            )
        return mask

    def _widen(self, new_k: int) -> None:
        pad = new_k - self._k
        zeros = np.zeros((self._n, pad), dtype=np.float64)
        self._dt = np.hstack((self._dt, zeros))
        self._a = np.hstack((self._a, zeros.copy()))
        self._v = np.hstack((self._v, zeros.copy()))
        self._p = np.hstack((self._p, zeros.copy()))
        dur_col = np.broadcast_to(self._duration[:, None], (self._n, pad)).copy()
        self._seg_start = np.hstack((self._seg_start, dur_col))
        self._seg_end = np.hstack((self._seg_end, dur_col.copy()))
        self._k = new_k

    def _write_row(self, idx: int, traj: TwoPointInterpolation) -> None:
        seg_count = len(traj.dt)
        if (
            len(traj.a) < seg_count
            or len(traj.v) < seg_count
            or len(traj.p) < seg_count
        ):
            raise ValueError(
                "Trajectory segment arrays (dt, a, v, p) have inconsistent lengths"
            )

        if seg_count > self._k:
            self._widen(seg_count)

        self._t0[idx] = traj.t0
        self._p0[idx] = traj.p0
        self._v0[idx] = traj.v0
        if getattr(traj, "case", 0) == -1:
            self._pe[idx] = traj.p0
            self._ve[idx] = traj.v0
        else:
            self._pe[idx] = traj.pe
            self._ve[idx] = traj.ve

        self._dt[idx, :] = 0.0
        self._a[idx, :] = 0.0
        self._v[idx, :] = 0.0
        self._p[idx, :] = 0.0

        if seg_count > 0:
            self._dt[idx, :seg_count] = traj.dt
            self._a[idx, :seg_count] = traj.a[:seg_count]
            self._v[idx, :seg_count] = traj.v[:seg_count]
            self._p[idx, :seg_count] = traj.p[:seg_count]

        if self._k > 0:
            np.cumsum(self._dt[idx], out=self._seg_end[idx])
            self._seg_start[idx, 0] = 0.0
            self._seg_start[idx, 1:] = self._seg_end[idx, :-1]
            self._duration[idx] = self._seg_end[idx, -1]
        else:
            self._duration[idx] = 0.0

        if self._auto_angle:
            self._is_angle[idx] = isinstance(traj, TwoAngleInterpolation)

    def _refresh_angle_flags(self) -> None:
        self._any_angle = bool(self._n > 0 and np.any(self._is_angle))
        self._all_angle = bool(self._n > 0 and np.all(self._is_angle))
