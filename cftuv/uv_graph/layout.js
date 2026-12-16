// Each particle is one quilt-local junction. Only whole oriented uses exert forces.
(() => {
  'use strict';
  const {hypot, max, min, abs, atan2, PI} = Math;
  const span = (items, axis) => {
    let lo = Infinity, hi = -Infinity;
    for (const a of items) { lo = min(lo, a[axis]); hi = max(hi, a[axis]); }
    return [lo,hi];
  };
  function bounds(points, gap) {
    const [x,u] = span(points,'x'), [y,v] = span(points,'y');
    return {x:x-gap, y:y-gap, width:u-x+2*gap, height:v-y+2*gap};
  }
  function shift(points, dx, dy) {
    for (const p of points) { p.x += dx; p.y += dy; }
  }

  // A concave loop can self-intersect when its curves are reduced to chords.
  // Seed just those simple cycles in walk order, retaining their winding.
  function openCrossings(points, cx, cy) {
    if (points.length<4 || !points.every(p=>p.links.length===2)) return;
    const cycle=[], seen=new Set();
    let prev=null, p=points[0];
    while (!seen.has(p)) {
      cycle.push(p);
      seen.add(p);
      const next=p.links.find(e=>e!==prev);
      p=next.a===p ? next.b:next.a;
      prev=next;
    }
    if (cycle.length!==points.length) return;
    const segments=cycle.map((a,i)=>[a,cycle[(i+1)%cycle.length]]);
    const turn=(a,b,c)=>(b.x-a.x)*(c.y-a.y)-(c.x-a.x)*(b.y-a.y);
    const crosses=segments.some(([a,b],i)=>segments.some(([u,v],j)=>i<j &&
      turn(a,b,u)*turn(a,b,v)<0 && turn(u,v,a)*turn(u,v,b)<0));
    if (!crosses) return;
    const winding=segments.reduce((s,[a,b])=>s+a.x*b.y-a.y*b.x,0)<0?-1:1;
    const angle=atan2(cycle[0].y-cy,cycle[0].x-cx);
    for (const [i,q] of cycle.entries()) {
      const phi=angle+winding*2*PI*i/cycle.length;
      q.x=cx+Math.cos(phi); q.y=cy+Math.sin(phi);
    }
  }

  // Project a recognised pair at a shared junction. Never span a cut.
  function joint(a,b,c,kind) {
    const dx=b.x-a.x, dy=b.y-a.y, ux=c.x-a.x, uy=c.y-a.y;
    const area=dx*uy-dy*ux;
    const right=kind==='ORTHOGONAL', straight=kind==='CONTINUES';
    const clearance=80*Math.sign(area)*Math.sqrt(abs(area)/(hypot(dx,dy)*hypot(ux,uy)||1));
    return () => {
      const x=b.x-a.x, y=b.y-a.y, u=c.x-a.x, v=c.y-a.y;
      let error=right ? x*u+y*v : x*v-y*u;
      if (!right && !straight) {
        const target=clearance*max(hypot(x,y),hypot(u,v));
        if (!target || error/target>=1) return;
        error-=target;
      }
      const bx=right?u:v, by=right?v:-u, cx=right?x:-y, cy=right?y:x;
      const ax=-bx-cx, ay=-by-cy;
      const step=error/(ax*ax+ay*ay+bx*bx+by*by+cx*cx+cy*cy || 1);
      a.x-=ax*step; a.y-=ay*step;
      b.x-=bx*step; b.y-=by*step;
      c.x-=cx*step; c.y-=cy*step;
    };
  }

  function relax(points, links, median) {
    const seed = bounds(points,0), n = points.length;
    const cx = seed.x + seed.width/2, cy = seed.y + seed.height/2;
    openCrossings(points,cx,cy);
    const frame = bounds(points,0);
    // Logarithmic lengths leave space for a small bevel next to a full wall.
    const springs = [];
    for (const e of links) {
      const {a,b} = e;
      if (a === b || (e.state === 'JOIN' && e.twin && e.id > e.twin)) continue;
      const dx = b.x-a.x, dy = b.y-a.y, d = hypot(dx,dy);
      const rest = min(335, 82 + 63*Math.log1p((e.length || median)/median));
      springs.push({a,b,rest,dx:d ? dx/d*rest : 0,dy:d ? dy/d*rest : 0,
                    stiffness: e.stiffness});
      a.degree++; b.degree++;
    }
    const joints=[];
    for (const e of links) for (const {peer,kind} of e.turns) {
      if (e.b===peer.a && e.a!==e.b && e.a!==peer.b && e.b!==peer.b)
        joints.push(joint(e.b,e.a,peer.b,kind));
    }
    for(const p of points) {
      const neighbours=[...new Set(p.links.map(e=>e.a===p?e.b:e.a))].filter(q=>q!==p);
      if(neighbours.length<3) continue;
      neighbours.sort((q,r)=>atan2(q.y-p.y,q.x-p.x)-atan2(r.y-p.y,r.x-p.x));
      for(const [j,b] of neighbours.entries()) joints.push(joint(p,b,neighbours[(j+1)%neighbours.length]));
    }
    const size = 156 * Math.sqrt(n);
    for (const [i,p] of points.entries()) {
      const theta = 2*PI*i/n;
      p.x = (p.x-cx)*size/max(frame.width,frame.height*.34,.00001) + .2*Math.cos(theta);
      p.y = (p.y-cy)*size/max(frame.height,frame.width*.34,.00001) + .2*Math.sin(theta);
      p.vx = p.vy = 0;
    }
    // Damped direction and length springs, local repulsion, node/edge clearance.
    function step(pin) {
      for (const p of points) p.fx = p.fy = 0;
      for (const s of springs) {
        const {a,b,rest,stiffness:k} = s;
        const x = b.x-a.x, y = b.y-a.y, d = hypot(x,y) || .001;
        const tension = .65*(d-rest)/d;
        const fx = x*tension + k*(x-s.dx), fy = y*tension + k*(y-s.dy);
        a.fx += fx; a.fy += fy; b.fx -= fx; b.fy -= fy;
      }
      const bins = new Map(), stride = 1048576;
      for (const p of points) {
        const idx = Math.floor(p.x/150) + stride*Math.floor(p.y/150);
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          const near = bins.get(idx + dy*stride+dx);
          if (!near) continue;
          for (const q of near) {
            const x = p.x-q.x, y = p.y-q.y, d = hypot(x,y) || .001;
            if (d >= 150) continue;
            const force = (.12*(150-d) + 2.6*max(0,95-d))/d;
            p.fx += x*force; p.fy += y*force; q.fx -= x*force; q.fy -= y*force;
          }
        }
        if (!bins.has(idx)) bins.set(idx, []);
        bins.get(idx).push(p);
      }
      for (const {a,b} of springs) {
        const dx = b.x-a.x, dy = b.y-a.y, l2 = dx*dx+dy*dy;
        if (!l2 || l2>1500*1500) continue;
        const left = Math.floor((min(a.x,b.x)-50)/150), right = Math.floor((max(a.x,b.x)+50)/150);
        const bottom = Math.floor((min(a.y,b.y)-50)/150), top = Math.floor((max(a.y,b.y)+50)/150);
        for (let x = left; x <= right; x++) for (let y = bottom; y <= top; y++) {
          const near = bins.get(x+y*stride);
          if (!near) continue;
          for (const p of near) {
            if (p === a || p === b) continue;
            const t = ((p.x-a.x)*dx + (p.y-a.y)*dy)/l2;
            if (t <= 0 || t >= 1) continue;
            const u = p.x-a.x-t*dx, v = p.y-a.y-t*dy, d = hypot(u,v) || .001;
            if (d > 50) continue;
            const f = (50-d)*2/d;
            p.fx += f*u; p.fy += f*v;
            a.fx -= f*u*(1-t); a.fy -= f*v*(1-t);
            b.fx -= f*u*t; b.fy -= f*v*t;
          }
        }
      }
      for (const p of points) {
        const h = .38/(1+p.degree);
        p.vx = .54*p.vx + h*p.fx;
        p.vy = .54*p.vy + h*p.fy;
        p.x += p.vx; p.y += p.vy;
      }
      for(let pass=0;pass<4;pass++) {
        for(const project of joints) project();
        if (pin) { pin.x=pin.tx; pin.y=pin.ty; pin.vx=pin.vy=0; }
      }
    }
    if (n>1) {
      for(let i=0;i<110;i++) step();
      // Finish projecting angular constraints once spring velocities have cooled.
      for(let i=0;i<96;i++) for(const project of joints) project();
    }
    const box = bounds(points, n===1 ? 78:39);
    shift(points,-box.x,-box.y);
    const part={points,links,step,width:box.width,height:box.height,cx,cy};
    for (const p of points) p.part=part;
    return part;
  }

  // Separate disconnected components and quilts, without adding artificial springs.
  function pack(items, gap, target) {
    if (items.length === 1) return items[0];
    const [left,right] = span(items,'cx'), [top,bottom] = span(items,'cy');
    const axis = right-left > bottom-top ? 'cx' : 'cy';
    items.sort((a,b)=>a[axis]-b[axis]);
    const count = items.reduce((s,it)=>s+it.points.length,0);
    let mid=0, used=0;
    while (mid < items.length-1 && (mid===0 || used+items[mid].points.length/2 < count/2))
      used += items[mid++].points.length;
    const a=pack(items.slice(0,mid),gap,1.25), b=pack(items.slice(mid),gap,1.25);
    const score = (w,h) => w*h*(1+abs(Math.log(w/h/target))*.65);
    const w = a.width+b.width+gap, h = a.height+b.height+gap;
    const horizontal = score(w,max(a.height,b.height)) < score(max(a.width,b.width),h);
    const width=horizontal ? w : max(a.width,b.width), height=horizontal ? max(a.height,b.height) : h;
    shift(a.points,horizontal ? 0 : (width-a.width)/2,horizontal ? (height-a.height)/2 : 0);
    shift(b.points,horizontal ? a.width+gap : (width-b.width)/2,horizontal ? (height-b.height)/2 : a.height+gap);
    return {points:a.points.concat(b.points),width,height,cx:(a.cx+b.cx)/2,cy:(a.cy+b.cy)/2};
  }

  function solve(data) {
    const nodes = new Map(data.nodes.map(n=>[n.id,n]));
    const vertices = new Map(data.lattice.vertices.map(p=>[p.id,{...p,x:0,y:0,degree:0,links:[]}]));
    const incoming = new Map(), fixed = new Set(), structures = new Set();
    for (const e of data.edges) {
      const to=nodes.get(e.target);
      if (!incoming.has(e.target)) incoming.set(e.target,[]);
      incoming.get(e.target).push(e.source);
      if (to.kind==='Compound' || to.kind==='Opening' || to.kind==='Relation' && to.refs.some(r=>r.role==='Spine')) structures.add(e.source);
      if (to.kind==='Constraint' && to.state==='APPLIED') fixed.add(e.source);
    }
    const edges = data.lattice.edges.map(e=>{
      const a=vertices.get(e.from), b=vertices.get(e.to);
      if (e.uv?.length) {
        [a.x,a.y]=e.uv[0]; a.y=-a.y;
        [b.x,b.y]=e.uv.at(-1); b.y=-b.y;
      }
      // A member reference is also emitted for a partial witness. Only
      // complete-use roles can change the spring between the two nodes.
      const {length, structure_roles:roles=[], structure_intervals:parts=[], source_edge_ids}=nodes.get(e.id).attrs;
      const link = {...e,a,b,length,spine:roles.includes('Spine'),rib:roles.includes('Rib'),
                    parts,slots:source_edge_ids.length,fixed:fixed.has(e.id),structural:structures.has(e.id)};
      a.links.push(link); if(a!==b) b.links.push(link);
      return link;
    });
    const index=new Map(edges.map(e=>[e.id,e]));
    for (const e of edges) {
      const node=nodes.get(e.id);
      const next=node.refs.find(r=>r.role==='Next');
      e.turns=next && !node.attrs.turn_to_next_intervals ? [{peer:index.get(next.id),kind:node.attrs.turn_to_next}] : [];
      const pair=index.get(e.twin);
      const both=e.state==='JOIN' && pair ? [e,pair] : [e];
      e.stiffness=both.some(k=>k.fixed) ? .86 : both.some(k=>k.spine || k.rib) ? .59 : .36;
    }
    for (const {kind,attrs} of nodes.values()) {
      if (kind==='Relation' && attrs.before && attrs.after && !attrs.before_span && !attrs.after_span &&
          ['CONTINUES','ORTHOGONAL'].includes(attrs.status))
        index.get(attrs.before).turns.push({peer:index.get(attrs.after),kind:attrs.status});
    }
    const lengths=edges.map(e=>e.length).filter(n=>n>0).sort((a,b)=>a-b);
    const median=lengths[Math.floor(lengths.length/2)] || 1;
    const quilts = new Map(), visited = new Set();
    for (const p of vertices.values()) {
      if (visited.has(p)) continue;
      const region=new Set([p]), links=new Set();
      for (const q of region) {
        visited.add(q);
        for (const link of q.links) {
          links.add(link);
          region.add(link.a); region.add(link.b);
        }
      }
      const part=relax([...region],links,median);
      if (!quilts.has(p.quilt)) quilts.set(p.quilt,[]);
      quilts.get(p.quilt).push(part);
    }
    const box=pack([...quilts.values()].map(group=>pack(group,20,1.5)),108,1.62);
    function members(id) {
      const ids=new Set(), pending=new Set([id]);
      for (const k of pending) {
        if (index.has(k)) ids.add(k);
        else for (const i of incoming.get(k) || []) {
          if (nodes.get(k)?.kind==='Directive' && nodes.get(i)?.kind==='Spine') continue;
          pending.add(i);
        }
      }
      return ids;
    }
    return {vertices,edges,index,box,members,parts:[...new Set(box.points.map(p=>p.part))]};
  }

  function svg(parent, tag, attrs={}, text) {
    const item = document.createElementNS('http://www.w3.org/2000/svg', tag);
    for (const key in attrs) item.setAttribute(key, attrs[key]);
    if (text) item.textContent = text;
    parent.append(item);
    return item;
  }
  // Opposite uses of a shared seam get their own hit targets, one on each side.
  function strand(parent,e) {
    const group=svg(parent,'g',{'data-id':e.id,class:'strand',role:'button',
      tabindex:0,'aria-label':e.label+' · '+e.state});
    svg(group,'title',{},e.label+' · '+e.state+' · '+e.from+' → '+e.to);
    const path=svg(group,'path',{fill:'none',stroke:'currentColor','vector-effect':'non-scaling-stroke'});
    // Open one-sided borders are straight strands in the lattice. Mark
    // only the ordered source slots used by the spine or rib, on that strand.
    const bands=e.parts.map(({role,segments})=>({
      role,segments,node:svg(group,'path',{fill:'none',stroke:role==='Spine'?'#f2cc66':'#82a9ff',
        'vector-effect':'non-scaling-stroke','pointer-events':'none'})
    }));
    const hit=svg(group,'path',{fill:'none',stroke:'transparent','pointer-events':'stroke',
                                'vector-effect':'non-scaling-stroke'});
    const arrow=svg(group,'g'), center=svg(group,'g');
    const tip=svg(arrow,'path',{d:'M-5 -3.5L3 0 -5 3.5Z',fill:'currentColor'});
    const label=svg(center,'text',{'text-anchor':'middle','dominant-baseline':'central',
      'paint-order':'stroke',stroke:'#13171d','stroke-width':3,'stroke-linejoin':'round',
      fill:'currentColor','font-family':'Consolas,monospace','font-size':11},e.label);
    const view={group,label,tip,hit,bands,update};
    function update() {
      const {a,b}=e, loop=a===b, dx=b.x-a.x, dy=b.y-a.y, d=hypot(dx,dy)||1;
      const angle=loop?0:atan2(dy,dx)*180/PI, bend=e.paired?min(12,d*.076):0;
      group.setAttribute('transform','translate('+a.x+' '+a.y+') rotate('+angle+')');
      const curve=loop?'M0 0 C-90 -94 90 -94 0 0':'M0 0 Q'+(d/2)+' '+(bend*2)+' '+d+' 0';
      path.setAttribute('d',curve);
      hit.setAttribute('d',curve);
      for (const {segments,node} of bands)
        node.setAttribute('d',segments.map(i=>'M'+(i*d/e.slots)+' 0H'+((i+1)*d/e.slots)).join(''));
      const t=.76;
      arrow.setAttribute('transform',loop?'translate(25 -51) rotate(65)':
        'translate('+d*t+' '+(4*bend*t*(1-t))+') rotate('+atan2(4*bend*(1-2*t),d)*180/PI+')');
      center.setAttribute('transform',loop?'translate(0 -70.5)':
        'translate('+d/2+' '+bend+') rotate('+(abs(angle)>90 ? 180 : 0)+')');
      view.side=loop?-1:(abs(angle)>90 ? -1:1)*(e.paired?1:-1);
      view.x=(a.x+b.x)/2; view.y=(a.y+b.y)/2;
      view.nx=loop?0:-dy/d; view.ny=loop?1:dx/d;
      view.d=loop?98:d; view.offset=loop?-70.5:bend;
    }
    update();
    return view;
  }

  // The equilibrium is also the stable frame for fitting, filtering and release.
  function motion(parts,vertices,world,redraw) {
    let pin=null, moving=[], start=0, frame=0;
    for (const part of parts) for (const p of part.points) {
      p.homeX=p.x; p.homeY=p.y; p.vx=p.vy=0;
    }
    function draw() {
      for (const part of moving) {
        for (const e of part.links) e.view.update();
        for (const p of part.points) {
          p.dot.setAttribute('cx',p.x);
          p.dot.setAttribute('cy',p.y);
        }
      }
    }
    function finish() {
      cancelAnimationFrame(frame);
      for (const part of moving) for (const p of part.points) {
        p.x=p.homeX; p.y=p.homeY; p.vx=p.vy=0;
      }
      draw();
      moving=[]; pin=null; frame=0;
      world.classList.remove('settling');
      redraw();
    }
    function tick(now) {
      if (!start) start=now;
      const progress=pin?0:min(1,(now-start)/780);
      if (progress>=1) return finish();
      for (const part of moving) {
        part.step(pin);
        for (const p of part.points) {
          if (p===pin) continue;
          const ease=.025+.975*progress**3;
          p.x+=(p.homeX-p.x)*ease;
          p.y+=(p.homeY-p.y)*ease;
        }
      }
      draw();
      frame=requestAnimationFrame(tick);
    }
    function startMotion(regions) {
      moving=regions; start=0;
      world.classList.add('settling');
      frame=requestAnimationFrame(tick);
    }
    if (!matchMedia('(prefers-reduced-motion: reduce)').matches) {
      for (const part of parts) {
        const box=bounds(part.points,0);
        for (const p of part.points) {
          p.x+=(box.x+box.width/2-p.x)*.46;
          p.y+=(box.y+box.height/2-p.y)*.46;
        }
      }
      startMotion(parts);
      draw();
    }
    return {
      finish,
      grab(id,x,y) {
        finish();
        pin=vertices.get(id);
        if (!pin) return false;
        pin.tx=x; pin.ty=y;
        startMotion([pin.part]);
        return true;
      },
      move(x,y) { if (pin) { pin.tx=x; pin.ty=y; } },
      release() { if (pin) { pin=null; start=0; } }
    };
  }

  window.UVGraphLayout = (data,world) => {
    if (!data.lattice.edges.length) return {fitBox:()=>null,paint:()=>({vertices:0,edges:0})};
    const {vertices,edges,index,box,members,parts}=solve(data);
    const lines=svg(world,'g'), dots=svg(world,'g',{fill:'#e7eef9'});
    for (const e of edges) {
      const twin=index.get(e.twin);
      e.paired=e.state==='JOIN' && twin?.from===e.to && twin.to===e.from;
      e.view=strand(lines,e);
    }
    for (const p of vertices.values()) p.dot=svg(dots,'circle',{'data-junction':p.id,cx:p.x,cy:p.y,
      stroke:'transparent','stroke-width':5,'vector-effect':'non-scaling-stroke','pointer-events':'all'});
    let settings;
    const animation=motion(parts,vertices,world,()=>{ if (settings) paint(...settings); });
    function visible(scope,id,f) {
      const isolate=f.isolate && members(f.isolate), focus=id && members(id);
      return edges.filter(e=>{
        if ((scope && scope!==e.quilt) || (isolate && !isolate.has(e.id)) || (focus && !focus.has(e.id))) return false;
        if (e.spine || e.rib || e.parts.length)
          return (e.spine && f.spine) || (e.rib && f.rib) || e.parts.some(p=>f[p.role.toLowerCase()]);
        return !f.only || e.structural;
      });
    }
    function fitBox(scope,id,f) {
      const chosen=visible(scope,id,f);
      if (!chosen.length) return null;
      return bounds(chosen.flatMap(e=>[e.a,e.b]).map(p=>({x:p.homeX,y:p.homeY})),chosen.some(e=>e.a===e.b)?80:36);
    }
    function paint(selected,scale,scope,f) {
      settings=[selected,scale,scope,f];
      const highlight=members(selected), shown=new Set(visible(scope,null,f)), active=new Set();
      const cell=52, occupied=new Map(), zoom=min(1,max(.56,scale*2));
      function available(x,y,w,h,force,edge) {
        const key=Math.floor(x/cell), row=Math.floor(y/cell);
        if (!force) for(let i=key-1;i<=key+1;i++) for(let j=row-1;j<=row+1;j++) {
          for (const p of occupied.get(i+','+j)||[]) {
            if(p.edge!==edge && abs(p.x-x)<p.w+w && abs(p.y-y)<p.h+h) return false;
          }
        }
        const k=key+','+row;
        if (!occupied.has(k)) occupied.set(k,[]);
        occupied.get(k).push({x,y,w,h,edge});
        return true;
      }
      for (const e of edges) {
        e.view.group.style.display=shown.has(e)?'':'none';
        if (!shown.has(e) || scale>1.5) continue;
        // Keep short neighbouring pChains clickable underneath longer labels.
        for (const t of [0,.25,.5,.75]) {
          const {offset,nx,ny}=e.view;
          const bend=4*t*(1-t)*offset;
          available((e.a.x+(e.b.x-e.a.x)*t+nx*bend)*scale,
                    (e.a.y+(e.b.y-e.a.y)*t+ny*bend)*scale,2,2,true,e);
        }
      }
      const sorted=[...shown].sort((a,b)=>Number(highlight.has(b.id))-Number(highlight.has(a.id)) ||
                                         b.view.d-a.view.d);
      for (const e of sorted) {
        const {group,label,tip,hit,d,side,x,y,nx,ny,offset}=e.view;
        const picked=highlight.has(e.id), solo=e.id===selected;
        const base=e.state==='JOIN'?'#65bcce':e.state==='CUT'?'#dfa265':'#91a3bc';
        const role=e.spine && f.spine?'#f2cc66':e.rib?'#82a9ff':base;
        for (const {role:name,node} of e.view.bands)
          node.style.display=f[name.toLowerCase()]?'':'none';
        group.style.color=solo || picked && role===base?'#64f5c8':role;
        group.setAttribute('aria-pressed',picked);
        group.setAttribute('stroke-width',picked?2.7:1.6*zoom);
        hit.setAttribute('stroke-width',e.paired ? min(13,max(4,offset*scale*1.5)):9);
        tip.setAttribute('transform','scale('+(picked?1:zoom)/scale+')');
        tip.style.display=d*scale<14 && !picked?'none':'';
        const delta=side*9;
        label.setAttribute('transform','scale('+1/scale+') translate(0 '+delta+')');
        const shift=offset*scale+(e.paired?9:-9);
        const width=e.label.length*3.18+3;
        const show=(solo || d*scale>width*2+8) &&
          available(x*scale+nx*shift,y*scale+ny*shift,abs(ny)*width+abs(nx)*6,
                    abs(nx)*width+abs(ny)*6,solo,e);
        label.style.visibility=show?'visible':'hidden';
        if (solo && lines.lastChild!==group) lines.append(group);
        active.add(e.a); active.add(e.b);
      }
      for (const p of vertices.values()) {
        p.dot.style.display=active.has(p)?'':'none';
        p.dot.setAttribute('r',3.5*zoom/scale);
      }
      return {vertices:active.size,edges:shown.size};
    }
    return {...animation,fitBox,paint};
  };
})();
