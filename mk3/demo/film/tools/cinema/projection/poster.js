// The movie starts with a fade from black. A still is visible only while
// the initial play button is visible, never during a seek or playback.
const poster=$('start');
poster.classList.add('poster');
poster.innerHTML='<span class="still" aria-hidden="true"></span>'+
  '<span class="front"><span class="eyebrow">'+(film.atelier?'Atelier · Extrait':'Film de simulation')+'</span>'+
  '<span class="display">Gravité</span><span class="watch">'+icon('play')+
  (film.atelier?'Lire l’extrait':'Lire le film')+'</span></span>';
showImage(poster.firstChild,7,3);
titled(poster,film.atelier?'Lire l’extrait Atelier':'Lire le film Gravité');
