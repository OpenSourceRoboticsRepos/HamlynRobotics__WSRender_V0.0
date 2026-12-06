function [k, v] = boundary(varargin)
% Octave replacement for MATLAB's boundary() (3-D only), which is not available in Octave.
%   [k, v] = boundary(P)        shrink factor s = 0.5 (MATLAB default)
%   [k, v] = boundary(P, s)     / boundary(x, y, z [, s])
% Follows MATLAB's documented construction: an alpha shape over the Delaunay tetrahedralisation,
% s = 0 -> convex hull, s = 1 -> tightest single-region alpha shape ("critical alpha").
% Here the critical alpha is the smallest circumradius at which (a) every input point belongs to a
% kept tetrahedron and (b) the kept tetrahedra form one face-connected region; intermediate s
% interpolates over the alpha spectrum like MATLAB does. Holes/fill options are not emulated, so
% volumes can differ somewhat from MATLAB's.
% k: boundary triangles (indices into the input points), v: enclosed volume.
  if nargin >= 3 && numel(varargin{2}) == numel(varargin{1}) && size(varargin{1},2) == 1
    P = [varargin{1}(:) varargin{2}(:) varargin{3}(:)];
    if nargin >= 4, s = varargin{4}; else, s = 0.5; end
  else
    P = varargin{1};
    if nargin >= 2, s = varargin{2}; else, s = 0.5; end
  end
  [Pu, ~, map] = unique(round(P * 1e9) / 1e9, 'rows');   % merge coincident points
  Pu = double(Pu);
  if s <= 0
    [k, v] = convhulln(Pu); k = remap(k, P, Pu, map); return;
  end
  T = delaunayn(Pu, {'Qt', 'Qbb', 'Qc', 'Qz'});
  % drop degenerate (flat) tets
  vol = tetvol(Pu, T);
  good = vol > 1e-14 * max(vol);
  T = T(good, :); vol = vol(good);
  R = circumradius(Pu, T);
  [Rs, ord] = sort(R);
  nT = size(T, 1); nP = size(Pu, 1);
  % (a) smallest alpha at which all points are covered
  firstIdx = inf(nP, 1);
  rank = zeros(nT, 1); rank(ord) = 1:nT;
  for c = 1:4
    firstIdx = min(firstIdx, accumarray(T(:,c), rank, [nP 1], @min, inf));
  end
  kCover = max(firstIdx);
  % (b) face adjacency; connected components of the kept tets via dmperm (CSparse) on a sparse
  % adjacency matrix; binary search for the first alpha rank >= kCover giving a single region
  F = [T(:,[1 2 3]); T(:,[1 2 4]); T(:,[1 3 4]); T(:,[2 3 4])];
  F = sort(F, 2); tid = repmat((1:nT)', 4, 1);
  [Fs, fo] = sortrows(F); ts = tid(fo);
  same = all(Fs(1:end-1,:) == Fs(2:end,:), 2);
  pairs = [ts([same; false]) ts([false; same])];        % tets sharing a face
  pr = max(rank(pairs(:,1)), rank(pairs(:,2)));         % rank at which the link appears
  ncomp = @(kk) count_regions(kk, ord, pairs(pr <= kk, :), nT);
  lo = kCover; hi = nT;
  if ncomp(lo) == 1
    kCrit = lo;
  else
    while hi - lo > 1
      mid = floor((lo + hi) / 2);
      if ncomp(mid) == 1, hi = mid; else, lo = mid; end
    end
    kCrit = hi;
  end
  % alpha spectrum (distinct radii >= critical), MATLAB-style interpolation by s
  spec = flipud(unique(Rs(kCrit:end)));
  idx = max(ceil((1 - s) * numel(spec)), 1);
  alpha = spec(idx);
  keep = R <= alpha * (1 + 1e-12);
  v = sum(vol(keep));
  % boundary faces = faces of kept tets that appear once among kept tets
  Tk = T(keep, :);
  Fk = sort([Tk(:,[1 2 3]); Tk(:,[1 2 4]); Tk(:,[1 3 4]); Tk(:,[2 3 4])], 2);
  [Fu, ~, j] = unique(Fk, 'rows'); cnt = accumarray(j, 1);
  k = remap(Fu(cnt == 1, :), P, Pu, map);
end

function c = count_regions(kk, ord, pairs, nT)
  % number of face-connected components among the kk tets with smallest circumradius
  sel = ord(1:kk);
  loc = zeros(nT, 1); loc(sel) = 1:kk;
  A = sparse([loc(pairs(:,1)); (1:kk)'], [loc(pairs(:,2)); (1:kk)'], 1, kk, kk);
  A = A + A';
  [~, ~, r] = dmperm(A);
  c = numel(r) - 1;
end

function k = remap(k, P, Pu, map)
  % map unique-point indices back to the first matching original index
  first = accumarray(map(:), (1:numel(map))', [size(Pu,1) 1], @min);
  k = first(k);
end

function v = tetvol(P, T)
  a = P(T(:,2),:) - P(T(:,1),:); b = P(T(:,3),:) - P(T(:,1),:); c = P(T(:,4),:) - P(T(:,1),:);
  v = abs(sum(a .* cross(b, c, 2), 2)) / 6;
end

function R = circumradius(P, T)
  a = P(T(:,2),:) - P(T(:,1),:); b = P(T(:,3),:) - P(T(:,1),:); c = P(T(:,4),:) - P(T(:,1),:);
  na = sum(a.^2, 2); nb = sum(b.^2, 2); nc = sum(c.^2, 2);
  num = na .* cross(b, c, 2) + nb .* cross(c, a, 2) + nc .* cross(a, b, 2);
  den = 2 * sum(a .* cross(b, c, 2), 2);
  R = sqrt(sum(num.^2, 2)) ./ abs(den);
end
