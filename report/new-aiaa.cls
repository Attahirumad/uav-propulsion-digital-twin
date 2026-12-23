%% new-aiaa.cls -- LOCAL STAND-IN for the official AIAA journal class.
%% It reproduces the layout of the AIAA "Preparation of Papers for AIAA
%% Technical Journals" template (Times 10 pt, single column, double spaced,
%% Roman-numbered centred section heads, "Fig." captions, lettrine opening).
%% To submit with the official class, delete this file and place the
%% official new-aiaa.cls (Overleaf AIAA template, "Download as zip") here.
%% main.tex uses only commands the official class also provides.
\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{new-aiaa}[2026/11/19 local stand-in of the AIAA journal class]
\newif\if@aiaaconf \@aiaaconffalse
\DeclareOption{journal}{\@aiaaconffalse}
\DeclareOption{conf}{\@aiaaconftrue}
\DeclareOption*{\PassOptionsToClass{\CurrentOption}{article}}
\ProcessOptions\relax
\LoadClass[10pt,letterpaper]{article}
\RequirePackage[margin=1in]{geometry}
\RequirePackage[T1]{fontenc}
\RequirePackage{mathptmx}
\RequirePackage{amsmath,amssymb}
\RequirePackage{graphicx}
\RequirePackage{authblk}
\RequirePackage{lettrine}
\RequirePackage{setspace}
\RequirePackage[labelfont=bf,labelsep=space,font=small]{caption}
\RequirePackage{titlesec}
\RequirePackage[hidelinks]{hyperref}
\if@aiaaconf\else\doublespacing\fi
\setlength{\parindent}{1.5em}
% figure label "Fig. n" as in AIAA journals
\renewcommand{\figurename}{Fig.}
\captionsetup[table]{labelsep=space}
% section heads: I. Introduction / A. Sub / 1. Subsub
\renewcommand{\thesection}{\Roman{section}}
\renewcommand{\thesubsection}{\Alph{subsection}}
\renewcommand{\thesubsubsection}{\arabic{subsubsection}}
\titleformat{\section}{\centering\normalfont\large\bfseries}{\thesection.}{0.5em}{}
\titleformat{\subsection}{\normalfont\normalsize\bfseries}{\thesubsection.}{0.5em}{}
\titleformat{\subsubsection}{\normalfont\normalsize\itshape}{\thesubsubsection.}{0.5em}{}
\titlespacing*{\section}{0pt}{1.5ex plus .5ex}{0.8ex}
\titlespacing*{\subsection}{0pt}{1.2ex plus .3ex}{0.4ex}
\titlespacing*{\subsubsection}{0pt}{1ex plus .3ex}{0.3ex}
% title block
\renewcommand\Authfont{\normalsize}
\renewcommand\Affilfont{\normalsize\itshape}
\setlength{\affilsep}{0.3em}
\renewcommand\Authand{\ \ and\ \ }
\renewcommand\Authands{,\ \ and\ \ }
\def\@maketitle{%
  \newpage\null\vskip 1em
  \begin{center}\singlespacing
  {\LARGE\@title\par}\vskip 1.2em
  {\@author\par}\vskip 0.5em
  \end{center}\par\vskip 1em}
% abstract: bold, indented both sides, no heading (as the AIAA template)
\renewenvironment{abstract}{\par\begin{list}{}{\leftmargin=0.5in\rightmargin=0.5in}\item\relax\bfseries}{\end{list}\par\vskip 1em}
% appendix: lettered sections
\g@addto@macro\appendix{\renewcommand{\thesection}{\Alph{section}}%
  \titleformat{\section}{\centering\normalfont\large\bfseries}{Appendix \thesection:}{0.5em}{}}
\endinput
